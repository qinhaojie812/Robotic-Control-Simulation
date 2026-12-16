#include <gtest/gtest.h>

#include "computed_torque_controller/quintic_trajectory.hpp"

namespace ctc = computed_torque_controller;

TEST(CommandSlew, SuppressesSpikeWithoutChangingNormalRamp) {
  bool limited = false;
  EXPECT_NEAR(ctc::clampCommandRate(0.01905, 0.02786, 0.15, 0.001, -1, 1, limited),
              0.02771, 1e-12);
  EXPECT_TRUE(limited);
  limited = false;
  EXPECT_DOUBLE_EQ(ctc::clampCommandRate(0.02781, 0.02786, 0.15, 0.001, -1, 1, limited), 0.02781);
  EXPECT_FALSE(limited);
}

TEST(CommandSlew, RetainsMandatoryTotalEffortBounds) {
  bool limited = false;
  EXPECT_DOUBLE_EQ(ctc::clampCommandRate(0.3, 0.0, 0.15, 0.001, 0.2, 0.4, limited), 0.2);
  EXPECT_TRUE(limited);
}

TEST(QuinticTrajectory, BoundaryConditionsAreSmooth) {
  const auto start = ctc::sampleQuintic(-0.3, 0.7, 0.0, 4.0);
  EXPECT_DOUBLE_EQ(start.position, -0.3);
  EXPECT_DOUBLE_EQ(start.velocity, 0.0);
  EXPECT_DOUBLE_EQ(start.acceleration, 0.0);

  const auto goal = ctc::sampleQuintic(-0.3, 0.7, 4.0, 4.0);
  EXPECT_DOUBLE_EQ(goal.position, 0.7);
  EXPECT_DOUBLE_EQ(goal.velocity, 0.0);
  EXPECT_DOUBLE_EQ(goal.acceleration, 0.0);
}

TEST(QuinticTrajectory, MidpointAndRateLimit) {
  const auto middle = ctc::sampleQuintic(0.0, 1.0, 1.0, 2.0);
  EXPECT_NEAR(middle.position, 0.5, 1e-12);
  EXPECT_GT(middle.velocity, 0.0);

  bool limited = false;
  const double output = ctc::clampRate(2.0, 1.0, 10.0, 0.01, limited);
  EXPECT_NEAR(output, 1.1, 1e-12);
  EXPECT_TRUE(limited);
}

TEST(QuinticTrajectory, ReferenceStaysBetweenEndpointsAndRespectsPeakSpeed) {
  constexpr double duration = 3.0;
  for (int i = 0; i <= 100; ++i) {
    const auto sample = ctc::sampleQuintic(0.6, -0.2, duration * i / 100.0, duration);
    EXPECT_GE(sample.position, -0.2);
    EXPECT_LE(sample.position, 0.6);
    EXPECT_LE(std::abs(sample.velocity), 1.875 * 0.8 / duration + 1e-12);
  }
}

TEST(TorqueSlew, HoldsPreviousEffortWhenSimulationTimeDoesNotAdvance) {
  bool limited = false;
  EXPECT_DOUBLE_EQ(ctc::clampRate(5.0, 2.0, 1000.0, 0.0, limited), 2.0);
  EXPECT_TRUE(limited);
}

TEST(SepticTrajectory, MatchesStationaryHoldThroughJerkAtBothEnds) {
  constexpr double duration = 2.0;
  constexpr double step = 1e-5;
  const auto sample = [](double time) {
    return ctc::samplePolynomial(ctc::TrajectoryProfile::kSeptic, 0.0, 1.0, time, duration);
  };
  EXPECT_DOUBLE_EQ(sample(0.0).position, 0.0);
  EXPECT_DOUBLE_EQ(sample(duration).position, 1.0);
  EXPECT_DOUBLE_EQ(sample(0.0).velocity, 0.0);
  EXPECT_DOUBLE_EQ(sample(duration).velocity, 0.0);
  EXPECT_DOUBLE_EQ(sample(0.0).acceleration, 0.0);
  EXPECT_DOUBLE_EQ(sample(duration).acceleration, 0.0);
  EXPECT_DOUBLE_EQ(sample(duration + step).acceleration, 0.0);
  EXPECT_NEAR(sample(step).acceleration / step, 0.0, 1e-3);
  EXPECT_NEAR(-sample(duration - step).acceleration / step, 0.0, 1e-3);
}

TEST(SepticTrajectory, ReverseMotionIsMonotonicAndMatchesPeakSpeedBound) {
  constexpr double duration = 2.0;
  constexpr auto profile = ctc::TrajectoryProfile::kSeptic;
  for (int i = 0; i <= 100; ++i) {
    const auto sample = ctc::samplePolynomial(profile, 0.6, -0.2, duration * i / 100.0, duration);
    EXPECT_GE(sample.position, -0.2);
    EXPECT_LE(sample.position, 0.6);
    EXPECT_LE(sample.velocity, 0.0);
    EXPECT_LE(std::abs(sample.velocity), ctc::peakNormalizedSpeed(profile) * 0.8 / duration + 1e-12);
  }
  EXPECT_NEAR(ctc::samplePolynomial(profile, 0.6, -0.2, duration / 2.0, duration).velocity,
              -ctc::peakNormalizedSpeed(profile) * 0.8 / duration, 1e-12);
}

TEST(SepticTrajectory, VelocityAndAccelerationMatchPositionDerivatives) {
  constexpr double duration = 3.0;
  constexpr double step = 1e-5;
  const auto sample = [](double time) {
    return ctc::samplePolynomial(ctc::TrajectoryProfile::kSeptic, -0.2, 0.6, time, duration);
  };
  for (const double time : {0.3, 0.9, 1.8, 2.7}) {
    const auto before = sample(time - step);
    const auto current = sample(time);
    const auto after = sample(time + step);
    EXPECT_NEAR(current.velocity, (after.position - before.position) / (2.0 * step), 1e-8);
    EXPECT_NEAR(current.acceleration, (after.velocity - before.velocity) / (2.0 * step), 1e-8);
  }
}
