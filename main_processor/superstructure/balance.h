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
  // The share of the tipping limit to use; the rest covers the piece held, the
  // arm's own motion and the fit.
  double margin{0.65};
};

// The isotropic acceleration at which the load comes off any pair of wheels is
// g * (minimum horizontal distance from the CG to a wheel line) / (its height).
// Returns 0.0 on non-finite inputs or invalid balance parameters; returns
// `kMinStableAccelMps2` when the CG reaches or crosses the support polygon.
inline double MaxStableAccelMps2(const Balance& balance, double shoulder_rad,
                                 double extension_m) noexcept {
  constexpr double kGravityMps2 = 9.81;
  if (!std::isfinite(shoulder_rad) || !std::isfinite(extension_m) ||
      !std::isfinite(balance.base_height_m) || !std::isfinite(balance.arm_m) ||
      !std::isfinite(balance.per_extension) ||
      !std::isfinite(balance.base_forward_m) ||
      !std::isfinite(balance.half_wheelbase_m) ||
      !std::isfinite(balance.half_track_m) || !std::isfinite(balance.margin) ||
      !(balance.base_height_m > 0.0) || !(balance.arm_m >= 0.0) ||
      !(balance.per_extension >= 0.0) || !(balance.half_wheelbase_m > 0.0) ||
      !(balance.half_track_m > 0.0) || !(balance.margin > 0.0) ||
      !(balance.margin <= 1.0)) {
    return 0.0;
  }
  const double reach_m =
      balance.arm_m + balance.per_extension * std::max(extension_m, 0.0);
  const double height_m =
      balance.base_height_m + reach_m * std::max(std::sin(shoulder_rad), 0.0);
  const double forward_m =
      balance.base_forward_m + reach_m * std::cos(shoulder_rad);
  const double lever_m = std::min(
      balance.half_wheelbase_m - std::abs(forward_m), balance.half_track_m);
  if (!(lever_m > 0.0)) return kMinStableAccelMps2;
  return std::max(balance.margin * kGravityMps2 * lever_m / height_m,
                  kMinStableAccelMps2);
}

}  // namespace superstructure
