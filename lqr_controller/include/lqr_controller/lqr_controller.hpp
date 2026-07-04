// Copyright (c) 2026 Rahgir Rafi
// Licensed under the MIT License.

#ifndef LQR_CONTROLLER__LQR_CONTROLLER_HPP_
#define LQR_CONTROLLER__LQR_CONTROLLER_HPP_

#include <string>
#include <vector>

#include "kontrolem_controllers_base/state_feedback_controller.hpp"

namespace lqr_controller
{

/// Chainable ros2_control controller for an LQR state-feedback artifact.
///
/// All runtime math lives in the base: this class only pins the accepted
/// artifact controller_type to "lqr". LQG/H-infinity export the identical
/// dynamic-compensator form and are served by their own thin packages over
/// kontrolem_controllers_base::OutputFeedbackController.
class LqrController : public kontrolem_controllers_base::StateFeedbackController
{
protected:
  std::vector<std::string> allowed_controller_types() const override { return {"lqr"}; }
};

}  // namespace lqr_controller

#endif  // LQR_CONTROLLER__LQR_CONTROLLER_HPP_
