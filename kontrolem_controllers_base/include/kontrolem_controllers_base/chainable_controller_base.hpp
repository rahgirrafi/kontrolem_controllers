// Copyright (c) 2026 Rahgir Rafi
// Licensed under the MIT License.

#ifndef KONTROLEM_CONTROLLERS_BASE__CHAINABLE_CONTROLLER_BASE_HPP_
#define KONTROLEM_CONTROLLERS_BASE__CHAINABLE_CONTROLLER_BASE_HPP_

#include <Eigen/Dense>
#include <memory>
#include <string>
#include <vector>

#include "controller_interface/chainable_controller_interface.hpp"
#include "kontrolem_controller_parameters.hpp"
#include "kontrolem_controllers_base/artifact.hpp"
#include "kontrolem_controllers_base/validity_guard.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace kontrolem_controllers_base
{

/// Common glue for all Kontrol'Em controllers: artifact loading, interface
/// configuration (effort commands on the actuated joints, position/velocity
/// states on all joints), deviation-state assembly, the validity guard, the
/// chainable reference-interface plumbing, and the unchained ~/reference
/// topic (std_msgs/Float64MultiArray, one value per reference interface,
/// absolute units).
///
/// Concrete controllers implement the law via the small virtual surface
/// below; their update path must stay allocation-free.
class KontrolemChainableController : public controller_interface::ChainableControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;

  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

protected:
  // --- contract for concrete controllers --------------------------------
  /// Artifact controller_type values this plugin accepts (e.g. {"lqr"}).
  virtual std::vector<std::string> allowed_controller_types() const = 0;
  /// True if the law (or guard) needs velocity state interfaces.
  virtual bool needs_velocity_state() const = 0;
  /// Names of the exported reference interfaces, without the controller
  /// prefix (e.g. "cart_joint/position"). Called after the artifact loads.
  virtual std::vector<std::string> reference_interface_names() const = 0;
  /// Write the default (regulate-to-equilibrium) reference values.
  virtual void reset_references(std::vector<double> & references) const = 0;
  /// Allocate/configure the law from artifact_. Called from on_configure().
  virtual controller_interface::CallbackReturn configure_law() = 0;
  /// Reset law state (e.g. compensator state) on activation.
  virtual void reset_law() = 0;
  /// Compute the command into u_cmd_ from x_dev_ and reference_interfaces_.
  /// Runs in the realtime loop: no allocation, no locks, no blocking.
  virtual void compute_command() = 0;

  // --- ChainableControllerInterface --------------------------------------
  std::vector<hardware_interface::CommandInterface> on_export_reference_interfaces() override;
  controller_interface::return_type update_reference_from_subscribers() override;
  controller_interface::return_type update_and_write_commands(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  /// Effective discretization rate: the update_rate parameter if set,
  /// otherwise the controller manager's rate. 0 if neither is available.
  unsigned int effective_update_rate() const;

  // --- shared state -------------------------------------------------------
  Artifact artifact_;
  std::shared_ptr<kontrolem_controller::ParamListener> param_listener_;
  kontrolem_controller::Params params_;

  ValidityGuard guard_;
  SafeAction safe_action_{SafeAction::kHoldUEq};

  /// Deviation state [q - q_eq, qdot]; the velocity half stays zero when
  /// velocity state interfaces are not claimed.
  Eigen::VectorXd x_dev_;
  /// Command written to the hardware, one entry per actuated joint.
  Eigen::VectorXd u_cmd_;

private:
  // Indices into state_interfaces_ / command_interfaces_, resolved by name
  // in on_activate() so no ordering assumption is made.
  std::vector<std::size_t> pos_state_index_;
  std::vector<std::size_t> vel_state_index_;
  std::vector<std::size_t> cmd_index_;

  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr reference_subscriber_;
  realtime_tools::RealtimeBuffer<std::shared_ptr<std_msgs::msg::Float64MultiArray>>
    reference_buffer_;
};

}  // namespace kontrolem_controllers_base

#endif  // KONTROLEM_CONTROLLERS_BASE__CHAINABLE_CONTROLLER_BASE_HPP_
