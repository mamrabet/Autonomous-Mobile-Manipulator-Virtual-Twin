#include "core/kinematics/trajectory.hpp"

#include <gtest/gtest.h>

#include <Eigen/Core>
#include <stdexcept>

namespace apex::kinematics {
namespace {

constexpr double kEps = 1e-9;

TEST(QuinticTrajectoryTest, RestToRestSatisfiesZeroVelocityAndAccelerationEndpoints) {
  Eigen::VectorXd q0(3);
  Eigen::VectorXd qf(3);
  q0 << 0.0, -0.5, 1.2;
  qf << 1.0, 0.5, -0.8;

  const QuinticTrajectory traj(q0, qf, 2.0);
  const TrajectoryPoint start = traj.sample(0.0);
  const TrajectoryPoint mid = traj.sample(1.0);
  const TrajectoryPoint end = traj.sample(2.0);

  EXPECT_TRUE(start.position.isApprox(q0, kEps));
  EXPECT_TRUE(start.velocity.isZero(kEps));
  EXPECT_TRUE(start.acceleration.isZero(kEps));

  // Minimum-jerk profile is symmetric: at t = T/2, position is exact midpoint and accel is 0.
  EXPECT_TRUE(mid.position.isApprox(0.5 * (q0 + qf), kEps));
  EXPECT_TRUE(mid.acceleration.isZero(kEps));

  EXPECT_TRUE(end.position.isApprox(qf, kEps));
  EXPECT_TRUE(end.velocity.isZero(kEps));
  EXPECT_TRUE(end.acceleration.isZero(kEps));
}

TEST(QuinticTrajectoryTest, GeneralBoundaryConditionsAreMetExactly) {
  Eigen::VectorXd q0(2), v0(2), a0(2), qf(2), vf(2), af(2);
  q0 << 0.2, -0.4;
  v0 << 0.3, 0.1;
  a0 << -0.5, 0.4;
  qf << 1.5, 0.9;
  vf << -0.2, 0.6;
  af << 0.3, -0.7;

  const QuinticTrajectory traj(q0, v0, a0, qf, vf, af, 1.6);
  const TrajectoryPoint p0 = traj.sample(0.0);
  const TrajectoryPoint pf = traj.sample(1.6);

  EXPECT_TRUE(p0.position.isApprox(q0, kEps));
  EXPECT_TRUE(p0.velocity.isApprox(v0, kEps));
  EXPECT_TRUE(p0.acceleration.isApprox(a0, kEps));

  EXPECT_TRUE(pf.position.isApprox(qf, kEps));
  EXPECT_TRUE(pf.velocity.isApprox(vf, kEps));
  EXPECT_TRUE(pf.acceleration.isApprox(af, kEps));
}

TEST(QuinticTrajectoryTest, AnalyticalDerivativesMatchFiniteDifferences) {
  Eigen::VectorXd q0(6), v0(6), a0(6), qf(6), vf(6), af(6);
  q0 << 0.1, -0.2, 0.3, -0.4, 0.5, -0.6;
  v0 << 0.2, 0.1, -0.1, 0.3, -0.2, 0.0;
  a0 << -0.1, 0.2, 0.1, -0.3, 0.0, 0.2;
  qf << 1.0, 0.8, -0.5, 0.6, -0.3, 0.9;
  vf << 0.0, -0.2, 0.1, 0.2, -0.1, 0.3;
  af << 0.2, -0.1, -0.2, 0.1, 0.3, -0.2;

  const QuinticTrajectory traj(q0, v0, a0, qf, vf, af, 2.5);
  constexpr double h = 1e-6;
  for (double t : {0.3, 1.1, 2.2}) {
    const TrajectoryPoint pt = traj.sample(t);
    const TrajectoryPoint pt_plus = traj.sample(t + h);
    const TrajectoryPoint pt_minus = traj.sample(t - h);

    const Eigen::VectorXd num_v = (pt_plus.position - pt_minus.position) / (2.0 * h);
    const Eigen::VectorXd num_a = (pt_plus.velocity - pt_minus.velocity) / (2.0 * h);
    EXPECT_TRUE(pt.velocity.isApprox(num_v, 1e-6));
    EXPECT_TRUE(pt.acceleration.isApprox(num_a, 1e-6));
  }
}

TEST(QuinticTrajectoryTest, UniformSamplingEndsAtExactDuration) {
  const Eigen::VectorXd q0 = Eigen::VectorXd::Zero(6);
  const Eigen::VectorXd qf = Eigen::VectorXd::Ones(6);
  const QuinticTrajectory traj(q0, qf, 1.0);

  const auto samples = traj.sample_uniform(0.05);
  ASSERT_EQ(samples.size(), 21U);
  EXPECT_DOUBLE_EQ(samples.front().time, 0.0);
  EXPECT_DOUBLE_EQ(samples.back().time, 1.0);
  EXPECT_TRUE(samples.back().position.isApprox(qf, kEps));
}

TEST(QuinticTrajectoryTest, RejectsInvalidArguments) {
  const Eigen::VectorXd q2 = Eigen::VectorXd::Zero(2);
  const Eigen::VectorXd q3 = Eigen::VectorXd::Zero(3);

  EXPECT_THROW((void)QuinticTrajectory(q2, q2, 0.0), std::invalid_argument);
  EXPECT_THROW((void)QuinticTrajectory(q2, q3, 1.0), std::invalid_argument);
  EXPECT_THROW((void)QuinticTrajectory(Eigen::VectorXd{}, Eigen::VectorXd{}, 1.0),
               std::invalid_argument);

  const QuinticTrajectory valid(q2, q2, 1.0);
  EXPECT_THROW((void)valid.sample_uniform(0.0), std::invalid_argument);
}

}  // namespace
}  // namespace apex::kinematics
