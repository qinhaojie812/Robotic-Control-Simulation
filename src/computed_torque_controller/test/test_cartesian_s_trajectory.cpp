#include <gtest/gtest.h>

#include "computed_torque_controller/cartesian_s_trajectory.hpp"

namespace ctc = computed_torque_controller;

TEST(CartesianS, AlternatesAcrossTheCenterlineAtConstantHeight) {
  const auto offset = [](double phase) { return ctc::cartesianSOffset(phase, 0.06, 0.02); };
  EXPECT_TRUE(offset(0.0).isZero());
  EXPECT_NEAR(offset(0.25).y(), 0.02, 1e-12);
  EXPECT_NEAR(offset(0.5).y(), 0.0, 1e-12);
  EXPECT_NEAR(offset(0.75).y(), -0.02, 1e-12);
  EXPECT_TRUE(offset(1.0).isApprox(Eigen::Vector3d(0.06, 0.0, 0.0)));
}

TEST(JointPathSpline, InterpolatesKnotsAndJoinsWithContinuousAcceleration) {
  ctc::JointPathSpline spline;
  ctc::JointPathSpline::Knots knots;
  for (std::size_t i = 0; i < knots.size(); ++i) {
    const double phase = static_cast<double>(i) / ctc::JointPathSpline::kSegments;
    knots[i].setConstant(std::sin(3.0 * phase));
  }
  spline.fit(knots);
  for (std::size_t i = 0; i < knots.size(); ++i) {
    const double phase = static_cast<double>(i) / ctc::JointPathSpline::kSegments;
    EXPECT_TRUE(spline.sample(phase).position.isApprox(knots[i], 1e-12));
    if (i > 0 && i + 1 < knots.size()) {
      const auto before = spline.sample(phase - 1e-7);
      const auto after = spline.sample(phase + 1e-7);
      EXPECT_LT((before.phase_derivative - after.phase_derivative).norm(), 1e-5);
      EXPECT_LT((before.phase_second_derivative - after.phase_second_derivative).norm(), 1e-4);
    }
  }
}
