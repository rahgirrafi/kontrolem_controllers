// Copyright (c) 2026 Rahgir Rafi
// Licensed under the MIT License.

#include "kontrolem_controllers_base/chainable_controller_base.hpp"

#include <algorithm>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"

namespace kontrolem_controllers_base
{

namespace
{
/// Resolve a package://<pkg>/<relative/path> URI to an absolute filesystem
/// path so an artifact can be referenced independently of the install prefix.
/// Plain paths (absolute or relative) are returned unchanged.
std::string resolve_artifact_path(const std::string & path)
{
  constexpr const char * kPrefix = "package://";
  if (path.rfind(kPrefix, 0) != 0) {
    return path;
  }
  const std::string rest = path.substr(std::string(kPrefix).size());
  const auto slash = rest.find('/');
  if (slash == std::string::npos) {
    throw std::runtime_error(
      "artifact_path '" + path + "' is not a valid package:// URI (no '/' after package name)");
  }
  const std::string package = rest.substr(0, slash);
  const std::string relative = rest.substr(slash + 1);
  return ament_index_cpp::get_package_share_directory(package) + "/" + relative;
}
}  // namespace

controller_interface::CallbackReturn KontrolemChainableController::on_init()
{
  try {
    param_listener_ = std::make_shared<kontrolem_controller::ParamListener>(get_node());
    params_ = param_listener_->get_params();
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "parameter setup failed: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
KontrolemChainableController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  config.names.reserve(artifact_.actuated_joint_names.size());
  for (const auto & joint : artifact_.actuated_joint_names) {
    config.names.push_back(joint + "/" + params_.command_interface);
  }
  return config;
}

controller_interface::InterfaceConfiguration
KontrolemChainableController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  const auto n = artifact_.joint_names.size();
  config.names.reserve(needs_velocity_state() ? 2 * n : n);
  for (const auto & joint : artifact_.joint_names) {
    config.names.push_back(joint + "/" + params_.state_position_interface);
  }
  if (needs_velocity_state()) {
    for (const auto & joint : artifact_.joint_names) {
      config.names.push_back(joint + "/" + params_.state_velocity_interface);
    }
  }
  return config;
}

controller_interface::CallbackReturn KontrolemChainableController::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  params_ = param_listener_->get_params();

  if (params_.artifact_path.empty()) {
    RCLCPP_ERROR(get_node()->get_logger(), "parameter 'artifact_path' is not set");
    return controller_interface::CallbackReturn::ERROR;
  }
  std::string resolved_path;
  try {
    resolved_path = resolve_artifact_path(params_.artifact_path);
    artifact_ = load_artifact(resolved_path);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(
      get_node()->get_logger(), "failed to load '%s': %s", params_.artifact_path.c_str(),
      e.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  const auto allowed = allowed_controller_types();
  if (
    std::find(allowed.begin(), allowed.end(), artifact_.controller_type) == allowed.end())
  {
    std::string expected;
    for (const auto & t : allowed) {
      expected += (expected.empty() ? "" : ", ") + t;
    }
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "artifact '%s' has controller_type '%s'; this plugin runs only: %s",
      params_.artifact_path.c_str(), artifact_.controller_type.c_str(), expected.c_str());
    return controller_interface::CallbackReturn::ERROR;
  }

  // Validity guard bounds. Precedence per docs/export_contract.md:
  // per-joint parameter > artifact validity_region > global default.
  const Eigen::Index n = artifact_.n_joints();
  Eigen::VectorXd q_dev_max(n);
  const double global_bound = params_.validity.q_dev_max_default > 0.0
                                ? params_.validity.q_dev_max_default
                                : ValidityGuard::kUnbounded;
  for (Eigen::Index i = 0; i < n; ++i) {
    const auto & joint = artifact_.joint_names[static_cast<std::size_t>(i)];
    double bound = global_bound;
    if (const auto it = artifact_.validity_region.find(joint);
        it != artifact_.validity_region.end())
    {
      bound = it->second;
    }
    if (
      std::find(params_.validity_joints.begin(), params_.validity_joints.end(), joint) !=
      params_.validity_joints.end())
    {
      const double override_bound =
        params_.validity_overrides.validity_joints_map.at(joint).q_dev_max;
      bound = override_bound > 0.0 ? override_bound : ValidityGuard::kUnbounded;
    }
    q_dev_max(i) = bound;
  }
  guard_.configure(q_dev_max, needs_velocity_state() ? params_.validity.qd_max : 0.0);

  if (params_.validity.safe_action == "zero_command") {
    safe_action_ = SafeAction::kZeroCommand;
  } else if (params_.validity.safe_action == "deactivate") {
    safe_action_ = SafeAction::kDeactivate;
  } else {
    safe_action_ = SafeAction::kHoldUEq;
  }

  x_dev_.setZero(artifact_.n_states());
  u_cmd_ = artifact_.u_eq;

  if (const auto ret = configure_law(); ret != controller_interface::CallbackReturn::SUCCESS) {
    return ret;
  }

  reference_subscriber_ = get_node()->create_subscription<std_msgs::msg::Float64MultiArray>(
    "~/reference", rclcpp::SystemDefaultsQoS(),
    [this](const std::shared_ptr<std_msgs::msg::Float64MultiArray> msg)
    { reference_buffer_.writeFromNonRT(msg); });

  RCLCPP_INFO(
    get_node()->get_logger(),
    "loaded %s artifact '%s': %zu joints, %zu actuated, %zu outputs",
    artifact_.controller_type.c_str(), params_.artifact_path.c_str(),
    artifact_.joint_names.size(), artifact_.actuated_joint_names.size(),
    artifact_.output_names.size());
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn KontrolemChainableController::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  const auto find_interface = [](const auto & interfaces, const std::string & name) {
    for (std::size_t i = 0; i < interfaces.size(); ++i) {
      if (interfaces[i].get_name() == name) {
        return i;
      }
    }
    return interfaces.size();
  };

  const auto n = artifact_.joint_names.size();
  pos_state_index_.assign(n, 0);
  vel_state_index_.assign(n, 0);
  cmd_index_.assign(artifact_.actuated_joint_names.size(), 0);

  for (std::size_t i = 0; i < n; ++i) {
    const auto & joint = artifact_.joint_names[i];
    const auto pos = find_interface(state_interfaces_, joint + "/" + params_.state_position_interface);
    if (pos == state_interfaces_.size()) {
      RCLCPP_ERROR(
        get_node()->get_logger(), "missing state interface '%s/%s'", joint.c_str(),
        params_.state_position_interface.c_str());
      return controller_interface::CallbackReturn::ERROR;
    }
    pos_state_index_[i] = pos;
    if (needs_velocity_state()) {
      const auto vel =
        find_interface(state_interfaces_, joint + "/" + params_.state_velocity_interface);
      if (vel == state_interfaces_.size()) {
        RCLCPP_ERROR(
          get_node()->get_logger(), "missing state interface '%s/%s'", joint.c_str(),
          params_.state_velocity_interface.c_str());
        return controller_interface::CallbackReturn::ERROR;
      }
      vel_state_index_[i] = vel;
    }
  }
  for (std::size_t i = 0; i < artifact_.actuated_joint_names.size(); ++i) {
    const auto & joint = artifact_.actuated_joint_names[i];
    const auto cmd =
      find_interface(command_interfaces_, joint + "/" + params_.command_interface);
    if (cmd == command_interfaces_.size()) {
      RCLCPP_ERROR(
        get_node()->get_logger(), "missing command interface '%s/%s'", joint.c_str(),
        params_.command_interface.c_str());
      return controller_interface::CallbackReturn::ERROR;
    }
    cmd_index_[i] = cmd;
  }

  x_dev_.setZero();
  u_cmd_ = artifact_.u_eq;
  reset_law();
  reset_references(reference_interfaces_);
  reference_buffer_.reset();

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn KontrolemChainableController::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  for (auto & command_interface : command_interfaces_) {
    command_interface.set_value(0.0);
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::CommandInterface>
KontrolemChainableController::on_export_reference_interfaces()
{
  const auto names = reference_interface_names();
  reference_interfaces_.resize(names.size(), 0.0);
  reset_references(reference_interfaces_);

  std::vector<hardware_interface::CommandInterface> interfaces;
  interfaces.reserve(names.size());
  for (std::size_t i = 0; i < names.size(); ++i) {
    interfaces.emplace_back(get_node()->get_name(), names[i], &reference_interfaces_[i]);
  }
  return interfaces;
}

controller_interface::return_type
KontrolemChainableController::update_reference_from_subscribers()
{
  const auto msg = reference_buffer_.readFromRT();
  if (msg && *msg) {
    if ((*msg)->data.size() == reference_interfaces_.size()) {
      std::copy((*msg)->data.begin(), (*msg)->data.end(), reference_interfaces_.begin());
    } else {
      RCLCPP_WARN_THROTTLE(
        get_node()->get_logger(), *get_node()->get_clock(), 1000,
        "~/reference has %zu values, expected %zu - ignoring", (*msg)->data.size(),
        reference_interfaces_.size());
    }
  }
  return controller_interface::return_type::OK;
}

controller_interface::return_type KontrolemChainableController::update_and_write_commands(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  const Eigen::Index n = artifact_.n_joints();
  for (Eigen::Index i = 0; i < n; ++i) {
    const auto idx = static_cast<std::size_t>(i);
    x_dev_(i) = state_interfaces_[pos_state_index_[idx]].get_value() - artifact_.q_eq(i);
    if (needs_velocity_state()) {
      x_dev_(n + i) = state_interfaces_[vel_state_index_[idx]].get_value();
    }
  }

  const bool valid = guard_.check(x_dev_.head(n), x_dev_.tail(n));
  if (valid) {
    compute_command();
  } else {
    switch (safe_action_) {
      case SafeAction::kZeroCommand:
        u_cmd_.setZero();
        break;
      case SafeAction::kHoldUEq:
      case SafeAction::kDeactivate:
        u_cmd_ = artifact_.u_eq;
        break;
    }
    RCLCPP_WARN_THROTTLE(
      get_node()->get_logger(), *get_node()->get_clock(), 1000,
      "state left the linearization validity region - applying safe action '%s'",
      params_.validity.safe_action.c_str());
  }

  for (std::size_t i = 0; i < cmd_index_.size(); ++i) {
    command_interfaces_[cmd_index_[i]].set_value(u_cmd_(static_cast<Eigen::Index>(i)));
  }

  if (!valid && safe_action_ == SafeAction::kDeactivate) {
    return controller_interface::return_type::ERROR;
  }
  return controller_interface::return_type::OK;
}

unsigned int KontrolemChainableController::effective_update_rate() const
{
  if (params_.update_rate > 0) {
    return static_cast<unsigned int>(params_.update_rate);
  }
  return get_update_rate();
}

}  // namespace kontrolem_controllers_base
