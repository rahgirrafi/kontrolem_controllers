// Copyright (c) 2026 Rahgir Rafi
// Licensed under the MIT License.

#include "kontrolem_controllers_base/state_feedback_controller.hpp"

#include <string>
#include <vector>

namespace kontrolem_controllers_base
{

std::vector<std::string> StateFeedbackController::reference_interface_names() const
{
  std::vector<std::string> names;
  names.reserve(2 * artifact_.joint_names.size());
  for (const auto & joint : artifact_.joint_names) {
    names.push_back(joint + "/position");
  }
  for (const auto & joint : artifact_.joint_names) {
    names.push_back(joint + "/velocity");
  }
  return names;
}

void StateFeedbackController::reset_references(std::vector<double> & references) const
{
  const auto n = artifact_.joint_names.size();
  for (std::size_t i = 0; i < n; ++i) {
    references[i] = artifact_.q_eq(static_cast<Eigen::Index>(i));  // absolute position
    references[n + i] = 0.0;                                      // velocity
  }
}

controller_interface::CallbackReturn StateFeedbackController::configure_law()
{
  if (!artifact_.has_static_gain) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "artifact '%s' exports a dynamic compensator; this controller runs static gains only",
      artifact_.controller_type.c_str());
    return controller_interface::CallbackReturn::ERROR;
  }
  core_.configure(artifact_.K, artifact_.u_eq);
  x_ref_dev_.setZero(artifact_.n_states());
  return controller_interface::CallbackReturn::SUCCESS;
}

void StateFeedbackController::compute_command()
{
  const Eigen::Index n = artifact_.n_joints();
  for (Eigen::Index i = 0; i < n; ++i) {
    const auto idx = static_cast<std::size_t>(i);
    x_ref_dev_(i) = reference_interfaces_[idx] - artifact_.q_eq(i);
    x_ref_dev_(n + i) = reference_interfaces_[static_cast<std::size_t>(n) + idx];
  }
  u_cmd_ = core_.compute(x_dev_, x_ref_dev_);
}

std::vector<std::string> StateFeedbackController::error_labels() const
{
  // Error is the state error x - x_ref: positions then velocities.
  std::vector<std::string> labels;
  labels.reserve(2 * artifact_.joint_names.size());
  for (const auto & joint : artifact_.joint_names) {
    labels.push_back(joint + " (pos)");
  }
  for (const auto & joint : artifact_.joint_names) {
    labels.push_back(joint + " (vel)");
  }
  return labels;
}

}  // namespace kontrolem_controllers_base
