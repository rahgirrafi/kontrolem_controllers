// Copyright (c) 2026 Rahgir Rafi
// Licensed under the MIT License.

#ifndef KONTROLEM_CONTROLLERS_BASE__CHAINABLE_CONTROLLER_BASE_HPP_
#define KONTROLEM_CONTROLLERS_BASE__CHAINABLE_CONTROLLER_BASE_HPP_

#include <Eigen/Dense>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "controller_interface/chainable_controller_interface.hpp"
#include "kontrolem_controller_parameters.hpp"
#include "kontrolem_controllers_base/artifact.hpp"
#include "kontrolem_controllers_base/validity_guard.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/string.hpp"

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

  // --- optional diagnostics hooks (default: signal absent) ---------------
  /// The law's tracking-error vector for the diagnostics feed, or nullptr.
  /// State feedback returns the state error (x - x_ref, 2*n_joints);
  /// output feedback returns the output error (n_outputs).
  virtual const Eigen::VectorXd * tracking_error() const { return nullptr; }
  /// The estimator/compensator state xi for dynamic controllers, or nullptr
  /// for static-gain (LQR) controllers that carry no observer.
  virtual const Eigen::VectorXd * observer_state() const { return nullptr; }
  /// Human-readable name for each entry of the tracking-error vector, in the
  /// same order (e.g. "cart_joint (pos)" for state feedback, "cart_joint.q"
  /// for output feedback). Advertised once on ~/diagnostics_info so the live
  /// monitor can label the error channels. Empty => generic labels.
  virtual std::vector<std::string> error_labels() const { return {}; }

  // --- ChainableControllerInterface --------------------------------------
  std::vector<hardware_interface::CommandInterface> on_export_reference_interfaces() override;
  controller_interface::return_type update_reference_from_subscribers() override;
  controller_interface::return_type update_and_write_commands(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  /// Effective discretization rate: the update_rate parameter if set,
  /// otherwise the controller manager's rate. 0 if neither is available.
  unsigned int effective_update_rate() const;

  /// Build the ~/diagnostics publisher and its fixed MultiArrayLayout once
  /// (called from on_activate, after the interfaces/law are resolved).
  void setup_diagnostics();
  /// Fill the preallocated diagnostics array and publish it lock-free.
  /// Realtime-safe: only runs when enabled and trylock() succeeds.
  void publish_diagnostics(double t, double period_s, double update_us, bool valid);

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

  // --- diagnostics feed (opt-in, allocation-free after setup) -------------
  bool diag_enabled_{false};
  unsigned int diag_decimation_{1};
  unsigned int diag_counter_{0};
  std::unique_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float64MultiArray>> diag_pub_;
  // Latched channel-label metadata, published once so a late-joining monitor
  // can name the diagnostics channels (joint/output order is the artifact's).
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr diag_info_pub_;
  // Offsets into the flat data array, resolved once in setup_diagnostics().
  std::size_t diag_off_x_{0}, diag_off_ref_{0}, diag_off_err_{0};
  std::size_t diag_off_u_{0}, diag_off_xhat_{0};
  std::size_t diag_len_ref_{0}, diag_len_err_{0}, diag_len_xhat_{0};
};

}  // namespace kontrolem_controllers_base

#endif  // KONTROLEM_CONTROLLERS_BASE__CHAINABLE_CONTROLLER_BASE_HPP_
