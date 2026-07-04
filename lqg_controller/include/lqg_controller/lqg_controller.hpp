// Copyright (c) 2026 Rahgir Rafi
// Licensed under the MIT License.

#ifndef LQG_CONTROLLER__LQG_CONTROLLER_HPP_
#define LQG_CONTROLLER__LQG_CONTROLLER_HPP_

#include <string>
#include <vector>

#include "kontrolem_controllers_base/output_feedback_controller.hpp"

namespace lqg_controller
{

/// Chainable ros2_control controller for an LQG output-feedback artifact.
///
/// LQG exports the combined observer+regulator as a single dynamic
/// compensator (ctrl_A/B/C/D); all runtime math — Tustin discretization and
/// the compensator recurrence — lives in the base OutputFeedbackController.
/// This class only pins the accepted artifact controller_type to "lqg".
class LqgController : public kontrolem_controllers_base::OutputFeedbackController
{
protected:
  std::vector<std::string> allowed_controller_types() const override { return {"lqg"}; }
};

}  // namespace lqg_controller

#endif  // LQG_CONTROLLER__LQG_CONTROLLER_HPP_
