#include "core/kinematics/kinematic_chain.hpp"

#include <algorithm>
#include <cstddef>
#include <numbers>
#include <stdexcept>
#include <utility>

#include "core/math/quaternion.hpp"

namespace apex::kinematics {

KinematicChain::KinematicChain(std::vector<JointSpec> joints, const math::Transform3D& tcp_offset)
    : joints_(std::move(joints)), tcp_offset_(tcp_offset) {
  // Normalize joint axes (defaulting degenerate axes to +Z) and ensure lower <= upper limits.
  for (JointSpec& joint : joints_) {
    if (joint.axis.norm() <= 1e-12) {
      joint.axis = math::Vec3D{0.0, 0.0, 1.0};
    } else {
      joint.axis = joint.axis.normalized();
    }
    if (joint.lower_limit > joint.upper_limit) {
      std::swap(joint.lower_limit, joint.upper_limit);
    }
  }
}

Eigen::VectorXd KinematicChain::clamp_to_limits(const Eigen::VectorXd& q) const {
  if (static_cast<std::size_t>(q.size()) != joints_.size()) {
    throw std::invalid_argument("KinematicChain::clamp_to_limits: joint vector size mismatch.");
  }

  Eigen::VectorXd q_clamped = q;
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    const auto idx = static_cast<Eigen::Index>(i);
    q_clamped(idx) = std::clamp(q(idx), joints_[i].lower_limit, joints_[i].upper_limit);
  }
  return q_clamped;
}

std::vector<math::Transform3D> KinematicChain::link_transforms(const Eigen::VectorXd& q) const {
  if (static_cast<std::size_t>(q.size()) != joints_.size()) {
    throw std::invalid_argument("KinematicChain::link_transforms: joint vector size mismatch.");
  }

  std::vector<math::Transform3D> transforms;
  transforms.reserve(joints_.size() + 1);

  // Chain elementary URDF transforms: T_0^{i+1} = T_0^i * T_fixed_i * T_joint_i(q_i).
  math::Transform3D current = math::Transform3D::identity();
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    const JointSpec& joint = joints_[i];
    const double qi = q(static_cast<Eigen::Index>(i));

    const math::Transform3D joint_motion =
        (joint.type == JointType::kRevolute)
            ? math::Transform3D(math::Vec3D{0.0, 0.0, 0.0},
                                math::Quaternion::from_axis_angle(joint.axis, qi))
            : math::Transform3D(joint.axis * qi, math::Quaternion::identity());

    current = current * joint.origin_transform * joint_motion;
    transforms.push_back(current);
  }

  // Final entry is the end-effector TCP pose T_0^{tcp}(q).
  transforms.push_back(current * tcp_offset_);
  return transforms;
}

math::Transform3D KinematicChain::forward_kinematics(const Eigen::VectorXd& q) const {
  return link_transforms(q).back();
}

Eigen::Matrix<double, 6, Eigen::Dynamic> KinematicChain::compute_jacobian(
    const Eigen::VectorXd& q) const {
  const std::vector<math::Transform3D> transforms = link_transforms(q);
  const math::Vec3D p_e = transforms.back().translation();

  Eigen::Matrix<double, 6, Eigen::Dynamic> J =
      Eigen::Matrix<double, 6, Eigen::Dynamic>::Zero(6, static_cast<Eigen::Index>(joints_.size()));

  // Build the 6 x n base-frame Geometric Jacobian [v; omega] = J(q) * q_dot directly from
  // intermediate FK frames: because T_joint rotates/slides about axis a_i, transforms[i]
  // preserves both joint origin p_i and world-frame axis z_i = R_0^i * a_i.
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    const math::Vec3D p_i = transforms[i].translation();
    const math::Vec3D z_i = transforms[i].rotation().rotate(joints_[i].axis);

    math::Vec3D v_col{};
    math::Vec3D w_col{};
    if (joints_[i].type == JointType::kRevolute) {
      // Rigid-body lever arm: v = omega x r, omega = z_i.
      v_col = z_i.cross(p_e - p_i);
      w_col = z_i;
    } else {
      // Pure translation along joint axis z_i, zero angular contribution.
      v_col = z_i;
      w_col = math::Vec3D{0.0, 0.0, 0.0};
    }

    const auto col = static_cast<Eigen::Index>(i);
    J(0, col) = v_col.x;
    J(1, col) = v_col.y;
    J(2, col) = v_col.z;
    J(3, col) = w_col.x;
    J(4, col) = w_col.y;
    J(5, col) = w_col.z;
  }

  return J;
}

KinematicChain make_ur5e_chain() {
  constexpr double kPi = std::numbers::pi;
  std::vector<JointSpec> joints{
      JointSpec{
          .name = "shoulder_pan_joint",
          .type = JointType::kRevolute,
          .origin_transform =
              math::Transform3D(math::Vec3D{0.0, 0.0, 0.162}, math::Quaternion::identity()),
          .axis = math::Vec3D{0.0, 0.0, 1.0},
          .lower_limit = -kPi,
          .upper_limit = kPi,
      },
      JointSpec{
          .name = "shoulder_lift_joint",
          .type = JointType::kRevolute,
          .origin_transform = math::Transform3D::identity(),
          .axis = math::Vec3D{0.0, 1.0, 0.0},
          .lower_limit = -2.4,
          .upper_limit = 2.4,
      },
      JointSpec{
          .name = "elbow_joint",
          .type = JointType::kRevolute,
          .origin_transform =
              math::Transform3D(math::Vec3D{0.0, 0.0, 0.425}, math::Quaternion::identity()),
          .axis = math::Vec3D{0.0, 1.0, 0.0},
          .lower_limit = -2.8,
          .upper_limit = 2.8,
      },
      JointSpec{
          .name = "wrist_1_joint",
          .type = JointType::kRevolute,
          .origin_transform =
              math::Transform3D(math::Vec3D{0.0, 0.0, 0.392}, math::Quaternion::identity()),
          .axis = math::Vec3D{0.0, 1.0, 0.0},
          .lower_limit = -kPi,
          .upper_limit = kPi,
      },
      JointSpec{
          .name = "wrist_2_joint",
          .type = JointType::kRevolute,
          .origin_transform =
              math::Transform3D(math::Vec3D{0.0, 0.110, 0.0}, math::Quaternion::identity()),
          .axis = math::Vec3D{0.0, 0.0, 1.0},
          .lower_limit = -kPi,
          .upper_limit = kPi,
      },
      JointSpec{
          .name = "wrist_3_joint",
          .type = JointType::kRevolute,
          .origin_transform =
              math::Transform3D(math::Vec3D{0.0, 0.0, 0.095}, math::Quaternion::identity()),
          .axis = math::Vec3D{1.0, 0.0, 0.0},
          .lower_limit = -kPi,
          .upper_limit = kPi,
      },
  };

  // Fixed parallel-jaw gripper TCP extending +0.12 m along wrist_3 +X axis.
  const math::Transform3D tcp_offset(math::Vec3D{0.12, 0.0, 0.0}, math::Quaternion::identity());
  return KinematicChain(std::move(joints), tcp_offset);
}

}  // namespace apex::kinematics
