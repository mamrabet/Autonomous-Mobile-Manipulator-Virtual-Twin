#include <gtest/gtest.h>

#include <Eigen/Core>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <vector>

#include "core/kinematics/ik_solver.hpp"
#include "core/kinematics/kinematic_chain.hpp"
#include "core/math/quaternion.hpp"
#include "core/math/transform3d.hpp"
#include "core/math/vec3d.hpp"

namespace apex::kinematics {
namespace {

constexpr double kEps = 1e-6;

TEST(KinematicChainTest, Ur5eZeroPoseMatchesExactGeometry) {
  const KinematicChain arm = make_ur5e_chain();
  ASSERT_EQ(arm.dof(), 6U);

  const Eigen::VectorXd q = Eigen::VectorXd::Zero(6);
  const math::Transform3D tcp = arm.forward_kinematics(q);

  // At q = 0: x = 0.12 (TCP offset), y = 0.110 (wrist_2), z = 0.162 + 0.425 + 0.392 + 0.095 = 1.074
  EXPECT_NEAR(tcp.translation().x, 0.120, kEps);
  EXPECT_NEAR(tcp.translation().y, 0.110, kEps);
  EXPECT_NEAR(tcp.translation().z, 1.074, kEps);
  EXPECT_TRUE(tcp.rotation().is_approx(math::Quaternion::identity(), kEps));
}

TEST(KinematicChainTest, PlanarTwoLinkMatchesClosedFormTrigonometry) {
  // Simple 2-DOF arm rotating around +Z in the X-Y plane (L1 = 1.0 m, L2 = 0.5 m).
  const std::vector<JointSpec> joints{
      JointSpec{
          .name = "j1",
          .type = JointType::kRevolute,
          .origin_transform = math::Transform3D::identity(),
          .axis = math::Vec3D{0.0, 0.0, 1.0},
      },
      JointSpec{
          .name = "j2",
          .type = JointType::kRevolute,
          .origin_transform =
              math::Transform3D(math::Vec3D{1.0, 0.0, 0.0}, math::Quaternion::identity()),
          .axis = math::Vec3D{0.0, 0.0, 1.0},
      },
  };
  const KinematicChain arm(
      joints, math::Transform3D(math::Vec3D{0.5, 0.0, 0.0}, math::Quaternion::identity()));

  Eigen::VectorXd q(2);
  q << 0.4, 0.7;

  const math::Transform3D tcp = arm.forward_kinematics(q);
  const double expected_x = 1.0 * std::cos(q[0]) + 0.5 * std::cos(q[0] + q[1]);
  const double expected_y = 1.0 * std::sin(q[0]) + 0.5 * std::sin(q[0] + q[1]);

  EXPECT_NEAR(tcp.translation().x, expected_x, kEps);
  EXPECT_NEAR(tcp.translation().y, expected_y, kEps);
  EXPECT_NEAR(tcp.translation().z, 0.0, kEps);
  EXPECT_TRUE(tcp.rotation().is_approx(
      math::Quaternion::from_axis_angle(math::Vec3D{0.0, 0.0, 1.0}, q[0] + q[1]), kEps));
}

TEST(KinematicChainTest, GeometricJacobianMatchesCentralFiniteDifferences) {
  // The gold-standard verification of any analytical robotics Jacobian!
  const KinematicChain arm = make_ur5e_chain();
  Eigen::VectorXd q(6);
  q << 0.45, -0.60, 0.95, -0.35, 0.70, -0.50;

  const Eigen::Matrix<double, 6, Eigen::Dynamic> J = arm.compute_jacobian(q);
  ASSERT_EQ(J.rows(), 6);
  ASSERT_EQ(J.cols(), 6);

  constexpr double h = 1e-6;
  for (int i = 0; i < 6; ++i) {
    Eigen::VectorXd q_plus = q;
    Eigen::VectorXd q_minus = q;
    q_plus[i] += h;
    q_minus[i] -= h;

    const math::Transform3D T_plus = arm.forward_kinematics(q_plus);
    const math::Transform3D T_minus = arm.forward_kinematics(q_minus);

    // Finite-difference twist [v; omega] = compute_pose_error(T_minus, T_plus) / (2 * h).
    const Eigen::Matrix<double, 6, 1> col_fd = compute_pose_error(T_minus, T_plus) / (2.0 * h);
    for (int r = 0; r < 6; ++r) {
      EXPECT_NEAR(J(r, i), col_fd(r), 1e-5) << "Mismatch at J(" << r << ", " << i << ")";
    }
  }
}

TEST(KinematicChainTest, RejectsMismatchedJointVectorSize) {
  const KinematicChain arm = make_ur5e_chain();
  const Eigen::VectorXd wrong_q = Eigen::VectorXd::Zero(4);
  EXPECT_THROW((void)arm.forward_kinematics(wrong_q), std::invalid_argument);
  EXPECT_THROW((void)arm.compute_jacobian(wrong_q), std::invalid_argument);
}

TEST(DlsIkSolverTest, ConvergesOnReachableSixDofTargetPoses) {
  const KinematicChain arm = make_ur5e_chain();
  IkConfig cfg;
  cfg.max_iterations = 200;
  cfg.pos_tolerance = 1e-4;
  cfg.rot_tolerance = 1e-3;
  cfg.damping = 0.05;
  const DlsIkSolver solver(cfg);

  // Known ground-truth reachable configurations (avoiding exact joint-limit boundary).
  const std::vector<Eigen::VectorXd> target_qs = {
      (Eigen::VectorXd(6) << 0.5, -0.5, 1.1, -0.6, 0.4, -0.3).finished(),
      (Eigen::VectorXd(6) << -0.8, 0.4, -0.9, 0.7, -0.6, 0.8).finished(),
  };

  for (const Eigen::VectorXd& q_true : target_qs) {
    const math::Transform3D target_pose = arm.forward_kinematics(q_true);
    // Perturb initial guess noticeably away from the solution.
    const Eigen::VectorXd q_seed = arm.clamp_to_limits(
        q_true + (Eigen::VectorXd(6) << 0.25, -0.20, 0.30, -0.25, 0.20, -0.15).finished());

    const IkResult res = solver.solve(arm, target_pose, q_seed);
    EXPECT_TRUE(res.converged);
    EXPECT_LE(res.position_error, cfg.pos_tolerance);
    EXPECT_LE(res.orientation_error, cfg.rot_tolerance);

    const math::Transform3D achieved = arm.forward_kinematics(res.joint_angles);
    EXPECT_NEAR(achieved.translation().distance_to(target_pose.translation()), 0.0, 2e-4);
    EXPECT_TRUE(achieved.rotation().is_approx(target_pose.rotation(), 2e-3));
  }
}

TEST(DlsIkSolverTest, RemainsFiniteAndBoundedAtStretchedSingularity) {
  const KinematicChain arm = make_ur5e_chain();
  const DlsIkSolver solver;

  // Start right at the vertical stretched-out singularity (q = 0) and ask for an unreachable
  // point 0.5 m past full reach! Naive J^(-1) explodes to NaN/Inf; DLS stays smooth & bounded.
  const Eigen::VectorXd q_singular = Eigen::VectorXd::Zero(6);
  const math::Transform3D unreachable_target(math::Vec3D{0.12, 0.11, 1.80},
                                             math::Quaternion::identity());

  const IkResult res = solver.solve(arm, unreachable_target, q_singular);
  EXPECT_FALSE(res.converged);
  ASSERT_EQ(res.joint_angles.size(), 6);
  for (int i = 0; i < 6; ++i) {
    EXPECT_TRUE(std::isfinite(res.joint_angles[i]));
    EXPECT_GE(res.joint_angles[i], arm.joints()[static_cast<std::size_t>(i)].lower_limit - kEps);
    EXPECT_LE(res.joint_angles[i], arm.joints()[static_cast<std::size_t>(i)].upper_limit + kEps);
  }
}

}  // namespace
}  // namespace apex::kinematics
