// Copyright (c) 2026 Rahgir Rafi
// Licensed under the MIT License.

#ifndef KONTROLEM_CONTROLLERS_BASE__OUTPUT_FEEDBACK_CONTROLLER_HPP_
#define KONTROLEM_CONTROLLERS_BASE__OUTPUT_FEEDBACK_CONTROLLER_HPP_

#include <string>
#include <vector>

#include "kontrolem_controllers_base/chainable_controller_base.hpp"
#include "kontrolem_controllers_base/dynamic_compensator_core.hpp"

namespace kontrolem_controllers_base
{

/// Output-feedback flavor: runs the exported dynamic compensator
/// (ctrl_A/B/C/D, e.g. LQG or H-infinity) on the measured output deviation.
/// The continuous compensator is Tustin-discretized at the controller rate
/// in on_configure(). Exports one reference interface per artifact output
/// (absolute units; defaults regulate to the operating point).
///
/// Velocity state interfaces are claimed only if some output is a velocity
/// ("<joint>.qd") — the position-only case runs from encoders alone (then
/// the validity guard bounds positions only).
class OutputFeedbackController : public KontrolemChainableController
{
protected:
  bool needs_velocity_state() const override;
  std::vector<std::string> reference_interface_names() const override;
  void reset_references(std::vector<double> & references) const override;
  controller_interface::CallbackReturn configure_law() override;
  void reset_law() override { core_.reset(); }
  void compute_command() override;
  const Eigen::VectorXd * tracking_error() const override { return &y_err_; }
  const Eigen::VectorXd * observer_state() const override { return &core_.state(); }
  std::vector<std::string> error_labels() const override { return artifact_.output_names; }

private:
  DynamicCompensatorCore core_;
  Eigen::VectorXd y_err_;
};

}  // namespace kontrolem_controllers_base

#endif  // KONTROLEM_CONTROLLERS_BASE__OUTPUT_FEEDBACK_CONTROLLER_HPP_
