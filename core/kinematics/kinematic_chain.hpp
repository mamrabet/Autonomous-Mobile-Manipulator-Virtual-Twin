/**
 * @file kinematic_chain.hpp
 * @brief Serial manipulator Forward Kinematics (FK) and Geometric Jacobian J(q).
 *
 * Uses URDF-compatible elementary transforms: each actuated joint i applies
 *   T_{i-1}^i(q_i) = T_fixed_i * T_joint_i(q_i)
 * matching ROS 2 URDF <joint><origin> + <axis> conventions 1-to-1.
 */

#ifndef APEX_CORE_KINEMATICS_KINEMATIC_CHAIN_HPP_
#define APEX_CORE_KINEMATICS_KINEMATIC_CHAIN_HPP_

#include <Eigen/Core>
#include <cstddef>
#include <string>
#include <vector>

#include "core/math/transform3d.hpp"
#include "core/math/vec3d.hpp"

namespace apex::kinematics {

/**
 * @brief Actuated joint degree-of-freedom type.
 */
enum class JointType {
  kRevolute,   ///< Rotational joint around `axis` by angle q_i [rad].
  kPrismatic,  ///< Linear sliding joint along `axis` by displacement q_i [m].
};

/**
 * @brief Kinematic and mechanical specification of one actuated joint in a serial chain.
 */
struct JointSpec {
  std::string name{};                           ///< Human-readable / URDF joint name.
  JointType type{JointType::kRevolute};         ///< Revolute or prismatic motion.
  math::Transform3D origin_transform{};         ///< Fixed offset T_fixed_i from parent joint.
  math::Vec3D axis{0.0, 0.0, 1.0};              ///< Unit motion axis a_i in joint i's local frame.
  double lower_limit{-3.14159265358979323846};  ///< Mechanical lower joint limit [rad or m].
  double upper_limit{3.14159265358979323846};   ///< Mechanical upper joint limit [rad or m].
};

/**
 * @brief Serial rigid-body kinematic chain supporting 3D FK and 6 x n Geometric Jacobian.
 */
class KinematicChain {
 public:
  /**
   * @brief Constructs a kinematic chain from ordered actuated joints and a fixed TCP offset.
   *
   * Automatically normalizes each joint's axis vector and ensures lower_limit <= upper_limit.
   *
   * @param joints Ordered list of actuated joints from base {0} toward wrist {n}.
   * @param tcp_offset Constant rigid transform from last joint frame {n} to gripper TCP.
   */
  explicit KinematicChain(std::vector<JointSpec> joints,
                          const math::Transform3D& tcp_offset = math::Transform3D::identity());

  /// @brief Returns the number of actuated degrees of freedom n.
  [[nodiscard]] std::size_t dof() const noexcept { return joints_.size(); }

  /// @brief Returns the sanitized joint specifications.
  [[nodiscard]] const std::vector<JointSpec>& joints() const noexcept { return joints_; }

  /// @brief Returns the fixed transform from the last joint frame to the gripper TCP.
  [[nodiscard]] const math::Transform3D& tcp_offset() const noexcept { return tcp_offset_; }

  /**
   * @brief Clamps joint vector q element-wise into [lower_limit, upper_limit].
   *
   * Throws std::invalid_argument if q.size() != dof().
   */
  [[nodiscard]] Eigen::VectorXd clamp_to_limits(const Eigen::VectorXd& q) const;

  /**
   * @brief Computes cumulative base-to-joint transforms for every joint, plus final TCP pose.
   *
   * Returned vector has size `dof() + 1`:
   *   - `result[i]` for i in [0, dof()): transform T_0^{i+1}(q_1..q_{i+1}) at joint i's frame.
   *   - `result[dof()]`: final end-effector TCP pose T_0^{tcp}(q).
   *
   * Throws std::invalid_argument if q.size() != dof().
   */
  [[nodiscard]] std::vector<math::Transform3D> link_transforms(const Eigen::VectorXd& q) const;

  /**
   * @brief Computes end-effector (TCP) pose T_0^{tcp}(q) in the arm base frame {0}.
   *
   * Throws std::invalid_argument if q.size() != dof().
   */
  [[nodiscard]] math::Transform3D forward_kinematics(const Eigen::VectorXd& q) const;

  /**
   * @brief Computes the 6 x n Geometric Jacobian J(q) expressed in base frame {0}.
   *
   * Rows 0..2 correspond to TCP linear velocity v [m/s]; rows 3..5 correspond to
   * TCP angular velocity omega [rad/s]: [v; omega] = J(q) * q_dot.
   *
   * Throws std::invalid_argument if q.size() != dof().
   */
  [[nodiscard]] Eigen::Matrix<double, 6, Eigen::Dynamic> compute_jacobian(
      const Eigen::VectorXd& q) const;

 private:
  std::vector<JointSpec> joints_;
  math::Transform3D tcp_offset_{};
};

/**
 * @brief Builds our 6-DOF UR5e-class industrial arm kinematic chain (~0.95 m reach).
 */
[[nodiscard]] KinematicChain make_ur5e_chain();

}  // namespace apex::kinematics

#endif  // APEX_CORE_KINEMATICS_KINEMATIC_CHAIN_HPP_
