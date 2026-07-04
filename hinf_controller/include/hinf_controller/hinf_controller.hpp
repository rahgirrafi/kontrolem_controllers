// Copyright (c) 2026 Rahgir Rafi
// Licensed under the MIT License.

#ifndef HINF_CONTROLLER__HINF_CONTROLLER_HPP_
#define HINF_CONTROLLER__HINF_CONTROLLER_HPP_

#include <string>
#include <vector>

#include "kontrolem_controllers_base/output_feedback_controller.hpp"

namespace hinf_controller
{

/// Chainable ros2_control controller for an H-infinity output-feedback
/// artifact (general `hinf` or `hinf_mixsyn` designs).
///
/// H-infinity exports the synthesized controller as a dynamic compensator
/// (ctrl_A/B/C/D), structurally identical to LQG, so all runtime math lives
/// in the base OutputFeedbackController. This class only accepts the two
/// H-infinity controller_type tags. Whether velocity outputs are claimed is
/// decided by the artifact's output_names, not fixed here.
class HinfController : public kontrolem_controllers_base::OutputFeedbackController
{
protected:
  std::vector<std::string> allowed_controller_types() const override
  {
    return {"hinf", "hinf_mixsyn"};
  }
};

}  // namespace hinf_controller

#endif  // HINF_CONTROLLER__HINF_CONTROLLER_HPP_
