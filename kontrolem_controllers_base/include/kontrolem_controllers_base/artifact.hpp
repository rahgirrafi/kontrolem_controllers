// Copyright (c) 2026 Rahgir Rafi
// Licensed under the MIT License.

#ifndef KONTROLEM_CONTROLLERS_BASE__ARTIFACT_HPP_
#define KONTROLEM_CONTROLLERS_BASE__ARTIFACT_HPP_

#include <Eigen/Dense>
#include <map>
#include <string>
#include <vector>

namespace kontrolem_controllers_base
{

/// One entry of `output_names`, parsed: "<joint>.q" or "<joint>.qd".
struct OutputSpec
{
  Eigen::Index joint_index;  ///< index into Artifact::joint_names
  bool velocity;             ///< false: position deviation, true: velocity
};

/// In-memory form of a `<name>_ros2_control.yaml` bundle exported by
/// state_space_setup_assistant (see docs/export_contract.md).
///
/// Exactly one of `has_static_gain` / `has_dynamic_compensator` is true:
///   static : u = u_eq - K * x,           x = [q - q_eq, qdot]
///   dynamic: xi_dot = ctrl_A xi + ctrl_B y,  u = u_eq + ctrl_C xi + ctrl_D y
struct Artifact
{
  int schema_version{0};
  std::string controller_type;
  std::string name;

  std::vector<std::string> joint_names;
  std::vector<std::string> actuated_joint_names;
  std::vector<std::string> output_names;
  std::vector<OutputSpec> output_specs;

  Eigen::VectorXd q_eq;
  Eigen::VectorXd u_eq;

  bool has_static_gain{false};
  Eigen::MatrixXd K;  ///< n_actuated x 2*n_joints

  bool has_dynamic_compensator{false};
  Eigen::MatrixXd ctrl_A;  ///< n_ctrl x n_ctrl
  Eigen::MatrixXd ctrl_B;  ///< n_ctrl x n_outputs
  Eigen::MatrixXd ctrl_C;  ///< n_actuated x n_ctrl
  Eigen::MatrixXd ctrl_D;  ///< n_actuated x n_outputs

  /// Optional per-joint bound on |q - q_eq| (empty if the exporter did not
  /// emit a `validity_region` field).
  std::map<std::string, double> validity_region;

  Eigen::Index n_joints() const { return static_cast<Eigen::Index>(joint_names.size()); }
  Eigen::Index n_actuated() const
  {
    return static_cast<Eigen::Index>(actuated_joint_names.size());
  }
  Eigen::Index n_outputs() const { return static_cast<Eigen::Index>(output_names.size()); }
  Eigen::Index n_states() const { return 2 * n_joints(); }
};

/// Load and validate an artifact. Throws std::runtime_error with a
/// descriptive message on any schema violation (wrong version, missing
/// field, inconsistent shape, unknown output joint, both/neither of
/// K and ctrl_* present).
Artifact load_artifact(const std::string & path);

/// Same, but from a YAML string (used by tests).
Artifact load_artifact_from_string(const std::string & yaml);

}  // namespace kontrolem_controllers_base

#endif  // KONTROLEM_CONTROLLERS_BASE__ARTIFACT_HPP_
