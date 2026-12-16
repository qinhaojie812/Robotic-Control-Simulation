#pragma once

#include <algorithm>
#include <cmath>

namespace computed_torque_controller {

enum class TrajectoryProfile { kQuintic, kSeptic };

struct TrajectoryState {
  double position{0.0};
  double velocity{0.0};
  double acceleration{0.0};
};

constexpr double peakNormalizedSpeed(TrajectoryProfile profile) {
  return profile == TrajectoryProfile::kSeptic ? 2.1875 : 1.875;
}

inline TrajectoryState samplePolynomial(TrajectoryProfile profile, double start, double goal,
                                        double time, double duration) {
  if (!(duration > 0.0) || time <= 0.0) {
    return {start, 0.0, 0.0};
  }
  if (time >= duration) {
    return {goal, 0.0, 0.0};
  }

  const double u = std::clamp(time / duration, 0.0, 1.0);
  const double u2 = u * u;
  const double u3 = u2 * u;
  const double remaining = 1.0 - u;
  const double displacement = goal - start;

  double s;
  double ds_du;
  double d2s_du2;
  if (profile == TrajectoryProfile::kSeptic) {
    // The reference matches a stationary hold through jerk at both ends.
    s = u3 * u * (35.0 + u * (-84.0 + u * (70.0 - 20.0 * u)));
    ds_du = 140.0 * u3 * remaining * remaining * remaining;
    d2s_du2 = 420.0 * u2 * remaining * remaining * (1.0 - 2.0 * u);
  } else {
    s = u3 * (10.0 + u * (-15.0 + 6.0 * u));
    ds_du = 30.0 * u2 * remaining * remaining;
    d2s_du2 = 60.0 * u * remaining * (1.0 - 2.0 * u);
  }
  return {start + displacement * s, displacement * ds_du / duration,
          displacement * d2s_du2 / (duration * duration)};
}

inline TrajectoryState sampleQuintic(double start, double goal, double time, double duration) {
  return samplePolynomial(TrajectoryProfile::kQuintic, start, goal, time, duration);
}

inline double clampRate(double requested, double previous, double rate_limit, double dt,
                        bool& limited) {
  if (!(rate_limit > 0.0)) {
    return requested;
  }
  const double delta_limit = rate_limit * std::max(dt, 0.0);
  const double result = std::clamp(requested, previous - delta_limit, previous + delta_limit);
  limited = limited || std::abs(result - requested) > 1e-12;
  return result;
}

// Mandatory total-effort bounds take priority if their interval does not
// intersect the command slew interval.
inline double clampCommandRate(double requested, double previous, double rate, double dt,
                               double lower, double upper, bool& limited) {
  return std::clamp(clampRate(requested, previous, rate, dt, limited), lower, upper);
}

}  // namespace computed_torque_controller
