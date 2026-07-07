// Copyright (c) 2026 Rahgir Rafi
// Licensed under the MIT License.

#ifndef KONTROLEM_CONTROLLERS_BASE__STATE_FEEDBACK_CONTROLLER_HPP_
#define KONTROLEM_CONTROLLERS_BASE__STATE_FEEDBACK_CONTROLLER_HPP_

#include <string>
#include <vector>

#include "kontrolem_controllers_base/chainable_controller_base.hpp"
#include "kontrolem_controllers_base/static_gain_core.hpp"

namespace kontrolem_controllers_base
{

/// Full-state feedback flavor: u = u_eq - K * (x - x_ref) for artifacts with
/// a static gain K. Exports one position and one velocity reference
/// interface per joint (absolute units; defaults regulate to q_eq).
///
/// Concrete plugins (e.g. lqr_controller) only pin down
/// allowed_controller_types().
class StateFeedbackController : public KontrolemChainableController
{
protected:
  bool needs_velocity_state() const override { return true; }
  std::vector<std::string> reference_interface_names() const override;
  void reset_references(std::vector<double> & references) const override;
  controller_interface::CallbackReturn configure_law() override;
  void reset_law() override {}
  void compute_command() override;
  const Eigen::VectorXd * tracking_error() const override { return &core_.error(); }
  std::vector<std::string> error_labels() const override;

private:
  StaticGainCore core_;
  Eigen::VectorXd x_ref_dev_;
};

}  // namespace kontrolem_controllers_base

#endif  // KONTROLEM_CONTROLLERS_BASE__STATE_FEEDBACK_CONTROLLER_HPP_
