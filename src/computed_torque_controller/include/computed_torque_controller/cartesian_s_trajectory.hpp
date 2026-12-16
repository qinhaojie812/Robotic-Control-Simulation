#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

#include <Eigen/Core>

namespace computed_torque_controller {

inline Eigen::Vector3d cartesianSOffset(double phase, double length, double amplitude) {
  constexpr double kTwoPi = 6.2831853071795864769;
  return {length * phase, amplitude * std::sin(kTwoPi * phase), 0.0};
}

// Natural cubic through equally spaced IK samples. Derivatives are with
// respect to phase in [0, 1]; the controller applies the time law separately.
class JointPathSpline {
 public:
  using JointVector = Eigen::Matrix<double, 7, 1>;
  static constexpr std::size_t kSegments = 180;
  using Knots = std::array<JointVector, kSegments + 1>;

  struct State {
    JointVector position;
    JointVector phase_derivative;
    JointVector phase_second_derivative;
  };

  void fit(const Knots& knots) {
    knots_ = knots;
    // Tridiagonal solve on the unit knot grid, with zero endpoint curvature.
    std::array<double, kSegments> upper{};
    curvature_.front().setZero();
    curvature_.back().setZero();
    for (std::size_t i = 1; i < kSegments; ++i) {
      upper[i] = 1.0 / (4.0 - upper[i - 1]);
      curvature_[i] = (6.0 * (knots_[i + 1] - 2.0 * knots_[i] + knots_[i - 1]) -
                       curvature_[i - 1]) * upper[i];
    }
    for (std::size_t i = kSegments - 1; i > 0; --i) {
      curvature_[i] -= upper[i] * curvature_[i + 1];
    }
  }

  State sample(double phase) const {
    const double x = std::clamp(phase, 0.0, 1.0) * kSegments;
    const std::size_t i = std::min(static_cast<std::size_t>(x), kSegments - 1);
    const double right = x - static_cast<double>(i);
    const double left = 1.0 - right;
    const auto& m0 = curvature_[i];
    const auto& m1 = curvature_[i + 1];
    return {
        left * knots_[i] + right * knots_[i + 1] +
            ((left * left * left - left) * m0 + (right * right * right - right) * m1) / 6.0,
        kSegments * (knots_[i + 1] - knots_[i] +
                     ((1.0 - 3.0 * left * left) * m0 + (3.0 * right * right - 1.0) * m1) / 6.0),
        (kSegments * kSegments) * (left * m0 + right * m1)
    };
  }

  const JointVector& start() const { return knots_.front(); }

  // The cubic and its derivative are bounded by their Bézier control points.
  std::array<JointVector, 4> controlPoints(std::size_t i) const {
    const auto& q0 = knots_[i];
    const auto& q1 = knots_[i + 1];
    const auto& m0 = curvature_[i];
    const auto& m1 = curvature_[i + 1];
    const JointVector slope0 = q1 - q0 - (2.0 * m0 + m1) / 6.0;
    const JointVector slope1 = q1 - q0 + (m0 + 2.0 * m1) / 6.0;
    return {q0, q0 + slope0 / 3.0, q1 - slope1 / 3.0, q1};
  }

 private:
  Knots knots_;
  Knots curvature_;
};

}  // namespace computed_torque_controller
