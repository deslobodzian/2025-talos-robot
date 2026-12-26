#pragma once

#include <algorithm>
#include <cmath>

namespace superstructure {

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
  // From the wheels' centre to the line between two of them.
  double half_wheelbase_m{0.289};
  // The share of the tipping limit to use; the rest covers the piece held, the
  // arm's own motion and the fit.
  double margin{0.65};
};

// The acceleration at which the load comes off a pair of wheels is
// g * (distance from the centre of gravity to their line) / (its height).
inline double MaxStableAccelMps2(const Balance& balance, double shoulder_rad,
                                 double extension_m) noexcept {
  constexpr double kGravityMps2 = 9.81;
  const double reach_m =
      balance.arm_m + balance.per_extension * std::max(extension_m, 0.0);
  const double height_m =
      balance.base_height_m + reach_m * std::max(std::sin(shoulder_rad), 0.0);
  const double forward_m =
      balance.base_forward_m + reach_m * std::cos(shoulder_rad);
  const double lever_m = balance.half_wheelbase_m - std::abs(forward_m);
  if (!(height_m > 0.0) || !(lever_m > 0.0)) return 0.0;
  return balance.margin * kGravityMps2 * lever_m / height_m;
}

}  // namespace superstructure
