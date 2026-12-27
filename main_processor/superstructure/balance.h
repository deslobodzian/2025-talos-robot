#pragma once

#include <algorithm>
#include <cmath>

namespace superstructure {

// Minimal positive acceleration floor returned when finite inputs and valid
// balance parameters place the CG at or outside the support polygon
// (`lever_m <= 0`). Keeping this strictly positive reserves `0.0` for
// unknown/unhealthy state so consumers fail closed to minimal acceleration
// instead of falling back upward to the default acceleration limit.
inline constexpr double kMinStableAccelMps2 = 0.1;

// Where the whole robot's centre of gravity is for an arm pose, and how hard
// that lets it accelerate. The defaults are fitted to the simulation model's
// masses (within 2.4 cm over the arm's range).
struct Balance {
  // Height above the carpet with the shoulder level, and what raising the arm
  // adds: `arm_m` for the arm itself, `per_extension` for each metre it
  // extends.
  double base_height_m{0.188};
  double arm_m{0.080};
  double per_extension{0.123};
  // Forward of the wheels' centre with the arm straight up.
  double base_forward_m{-0.043};
  // From the wheels' centre to the front/rear and left/right wheel lines
  // (matches drivetrain.geometry.modules).
  double half_wheelbase_m{0.288925};
  double half_track_m{0.263525};
  // The share of the tipping limit to use when the arm is stationary; the rest
  // covers the piece held and the fit.
  double margin{0.54};
  // Additional margin reserved per unit of shoulder angular speed (rad/s) and
  // extension linear speed (m/s) to cover dynamic arm reaction moments while
  // the arm is moving fast; clamped so the effective margin stays >=
  // `min_motion_margin`.
  double shoulder_vel_margin_per_radps{0.04};
  double extension_vel_margin_per_mps{0.06};
  double min_motion_margin{0.35};
  // Short lookahead horizon (s) along shoulder/extension speed limits so
  // raising the arm tightens acceleration ahead of motion instead of jumping
  // straight to the final pose in a single tick.
  double lookahead_s{0.25};
  double shoulder_speed_radps{4.1};
  double extension_speed_mps{3.2};
  // Slew-rate limits (m/s^3) on `max_stable_accel_mps2`: tightening (fall)
  // and relaxing (rise). 0.0 disables slew limiting in that direction.
  double max_accel_fall_rate_mps3{12.0};
  double max_accel_rise_rate_mps3{5.0};
};

inline bool BalanceValid(const Balance& balance) noexcept {
  return std::isfinite(balance.base_height_m) && std::isfinite(balance.arm_m) &&
         std::isfinite(balance.per_extension) &&
         std::isfinite(balance.base_forward_m) &&
         std::isfinite(balance.half_wheelbase_m) &&
         std::isfinite(balance.half_track_m) && std::isfinite(balance.margin) &&
         std::isfinite(balance.shoulder_vel_margin_per_radps) &&
         std::isfinite(balance.extension_vel_margin_per_mps) &&
         std::isfinite(balance.min_motion_margin) &&
         std::isfinite(balance.lookahead_s) &&
         std::isfinite(balance.shoulder_speed_radps) &&
         std::isfinite(balance.extension_speed_mps) &&
         std::isfinite(balance.max_accel_fall_rate_mps3) &&
         std::isfinite(balance.max_accel_rise_rate_mps3) &&
         balance.base_height_m > 0.0 && balance.arm_m >= 0.0 &&
         balance.per_extension >= 0.0 && balance.half_wheelbase_m > 0.0 &&
         balance.half_track_m > 0.0 && balance.margin > 0.0 &&
         balance.margin <= 1.0 &&
         balance.shoulder_vel_margin_per_radps >= 0.0 &&
         balance.extension_vel_margin_per_mps >= 0.0 &&
         balance.min_motion_margin > 0.0 &&
         balance.min_motion_margin <= balance.margin &&
         balance.lookahead_s >= 0.0 && balance.shoulder_speed_radps > 0.0 &&
         balance.extension_speed_mps > 0.0 &&
         balance.max_accel_fall_rate_mps3 >= 0.0 &&
         balance.max_accel_rise_rate_mps3 >= 0.0;
}

// The isotropic acceleration at which the load comes off any pair of wheels is
// g * (minimum horizontal distance from the CG to a wheel line) / (its height),
// scaled by an effective margin that derates smoothly while the shoulder or
// extension is moving. Returns 0.0 on non-finite inputs or invalid balance
// parameters; returns `kMinStableAccelMps2` when the CG reaches or crosses the
// support polygon.
inline double MaxStableAccelMps2(const Balance& balance, double shoulder_rad,
                                 double extension_m,
                                 double shoulder_vel_radps = 0.0,
                                 double extension_vel_mps = 0.0) noexcept {
  constexpr double kGravityMps2 = 9.81;
  if (!std::isfinite(shoulder_rad) || !std::isfinite(extension_m) ||
      !std::isfinite(shoulder_vel_radps) || !std::isfinite(extension_vel_mps) ||
      !BalanceValid(balance)) {
    return 0.0;
  }
  const double motion_derate =
      balance.shoulder_vel_margin_per_radps * std::abs(shoulder_vel_radps) +
      balance.extension_vel_margin_per_mps * std::abs(extension_vel_mps);
  const double effective_margin =
      std::max(balance.min_motion_margin, balance.margin - motion_derate);
  const double reach_m =
      balance.arm_m + balance.per_extension * std::max(extension_m, 0.0);
  const double height_m =
      balance.base_height_m + reach_m * std::max(std::sin(shoulder_rad), 0.0);
  const double forward_m =
      balance.base_forward_m + reach_m * std::cos(shoulder_rad);
  const double lever_m = std::min(
      balance.half_wheelbase_m - std::abs(forward_m), balance.half_track_m);
  if (!(lever_m > 0.0)) return kMinStableAccelMps2;
  return std::max(effective_margin * kGravityMps2 * lever_m / height_m,
                  kMinStableAccelMps2);
}

// Evaluates the target stable acceleration as the minimum of the current
// dynamic pose limit and a short-lookahead pose limit along shoulder/extension
// speed limits (respecting the shoulder-slew extension interlock).
inline double TargetStableAccelMps2(
    const Balance& balance, double shoulder_rad, double extension_m,
    double shoulder_vel_radps, double extension_vel_mps,
    double cmd_shoulder_rad, double cmd_extension_m,
    double desired_shoulder_rad, double desired_extension_m,
    double shoulder_retract_threshold_rad) noexcept {
  const double current_mps2 = MaxStableAccelMps2(
      balance, shoulder_rad, extension_m, shoulder_vel_radps,
      extension_vel_mps);
  if (!(current_mps2 > 0.0)) return 0.0;
  if (!(balance.lookahead_s > 0.0) || !std::isfinite(cmd_shoulder_rad) ||
      !std::isfinite(cmd_extension_m) || !std::isfinite(desired_shoulder_rad) ||
      !std::isfinite(desired_extension_m) ||
      !std::isfinite(shoulder_retract_threshold_rad)) {
    return current_mps2;
  }

  const auto step_toward = [](double cur, double target, double max_step) {
    return cur + std::clamp(target - cur, -max_step, max_step);
  };

  const double horizon_s = balance.lookahead_s;
  const double pred_shoulder_rad = step_toward(
      shoulder_rad, cmd_shoulder_rad, balance.shoulder_speed_radps * horizon_s);
  double pred_extension_m = step_toward(
      extension_m, cmd_extension_m, balance.extension_speed_mps * horizon_s);

  // If the shoulder is actively slewing toward `desired` and will clear the
  // retract threshold within `horizon_s`, let the lookahead extension begin
  // advancing toward `desired_extension_m` over the remaining horizon time.
  const double shoulder_err_rad = std::abs(desired_shoulder_rad - shoulder_rad);
  if (shoulder_err_rad > shoulder_retract_threshold_rad &&
      std::abs(cmd_shoulder_rad - desired_shoulder_rad) <= 1e-6) {
    const double t_clear_s = (shoulder_err_rad - shoulder_retract_threshold_rad) /
                             balance.shoulder_speed_radps;
    if (t_clear_s < horizon_s) {
      const double ext_at_clear_m =
          step_toward(extension_m, cmd_extension_m,
                      balance.extension_speed_mps * t_clear_s);
      pred_extension_m =
          step_toward(ext_at_clear_m, desired_extension_m,
                      balance.extension_speed_mps * (horizon_s - t_clear_s));
    }
  }

  const double lookahead_mps2 = MaxStableAccelMps2(
      balance, pred_shoulder_rad, pred_extension_m, shoulder_vel_radps,
      extension_vel_mps);
  if (!(lookahead_mps2 > 0.0)) return current_mps2;
  return std::min(current_mps2, lookahead_mps2);
}

// Asymmetric slew-rate limiter for `max_stable_accel_mps2` so transitions
// tighten smoothly ahead of arm raises and relax gently as the arm settles.
inline double SlewStableAccelMps2(const Balance& balance, double previous_mps2,
                                  double target_mps2, double dt_s) noexcept {
  constexpr double kMaxStepS = 0.25;
  if (!std::isfinite(target_mps2) || !(target_mps2 > 0.0) ||
      !BalanceValid(balance)) {
    return 0.0;
  }
  if (!std::isfinite(previous_mps2) || !(previous_mps2 > 0.0)) {
    return target_mps2;
  }
  if (!std::isfinite(dt_s) || dt_s <= 0.0) {
    return previous_mps2;
  }
  const double clamped_dt_s = std::min(dt_s, kMaxStepS);
  if (target_mps2 < previous_mps2 && balance.max_accel_fall_rate_mps3 > 0.0) {
    return std::max(target_mps2,
                    previous_mps2 -
                        balance.max_accel_fall_rate_mps3 * clamped_dt_s);
  }
  if (target_mps2 > previous_mps2 && balance.max_accel_rise_rate_mps3 > 0.0) {
    return std::min(target_mps2,
                    previous_mps2 +
                        balance.max_accel_rise_rate_mps3 * clamped_dt_s);
  }
  return target_mps2;
}

}  // namespace superstructure
