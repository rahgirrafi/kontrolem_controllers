// Copyright (c) 2026 Rahgir Rafi
// Licensed under the MIT License.

#include "hinf_controller/hinf_controller.hpp"

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  hinf_controller::HinfController, controller_interface::ChainableControllerInterface)
