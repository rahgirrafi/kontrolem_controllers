// Copyright (c) 2026 Rahgir Rafi
// Licensed under the MIT License.

#include "kontrolem_controllers_base/output_feedback_controller.hpp"

#include <algorithm>
#include <string>
#include <vector>

namespace kontrolem_controllers_base
{

bool OutputFeedbackController::needs_velocity_state() const
{
  return std::any_of(
    artifact_.output_specs.begin(), artifact_.output_specs.end(),
    [](const OutputSpec & spec) { return spec.velocity; });
}

std::vector<std::string> OutputFeedbackController::reference_interface_names() const
{
  std::vector<std::string> names;
  names.reserve(artifact_.output_specs.size());
  for (const auto & spec : artifact_.output_specs) {
    const auto & joint = artifact_.joint_names[static_cast<std::size_t>(spec.joint_index)];
    names.push_back(joint + (spec.velocity ? "/velocity" : "/position"));
  }
  return names;
}

void OutputFeedbackController::reset_references(std::vector<double> & references) const
{
  for (std::size_t i = 0; i < artifact_.output_specs.size(); ++i) {
    const auto & spec = artifact_.output_specs[i];
    references[i] = spec.velocity ? 0.0 : artifact_.q_eq(spec.joint_index);
  }
}

controller_interface::CallbackReturn OutputFeedbackController::configure_law()
{
  if (!artifact_.has_dynamic_compensator) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "artifact '%s' exports a static gain; this controller runs dynamic compensators only",
      artifact_.controller_type.c_str());
    return controller_interface::CallbackReturn::ERROR;
  }
  const auto rate = effective_update_rate();
  if (rate == 0) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "cannot determine the update rate for compensator discretization; set the "
      "'update_rate' parameter or run under a controller manager");
    return controller_interface::CallbackReturn::ERROR;
  }
  try {
    core_.configure(
      artifact_.ctrl_A, artifact_.ctrl_B, artifact_.ctrl_C, artifact_.ctrl_D, artifact_.u_eq,
      1.0 / static_cast<double>(rate));
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "%s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  y_err_.setZero(artifact_.n_outputs());
  RCLCPP_INFO(
    get_node()->get_logger(), "compensator discretized at %u Hz (Tustin)", rate);
  return controller_interface::CallbackReturn::SUCCESS;
}

void OutputFeedbackController::compute_command()
{
  const Eigen::Index n = artifact_.n_joints();
  for (std::size_t i = 0; i < artifact_.output_specs.size(); ++i) {
    const auto & spec = artifact_.output_specs[i];
    // x_dev_ already holds deviations, so measured - reference needs the
    // reference converted to deviation form as well.
    if (spec.velocity) {
      y_err_(static_cast<Eigen::Index>(i)) =
        x_dev_(n + spec.joint_index) - reference_interfaces_[i];
    } else {
      y_err_(static_cast<Eigen::Index>(i)) =
        x_dev_(spec.joint_index) - (reference_interfaces_[i] - artifact_.q_eq(spec.joint_index));
    }
  }
  u_cmd_ = core_.step(y_err_);
}

}  // namespace kontrolem_controllers_base
