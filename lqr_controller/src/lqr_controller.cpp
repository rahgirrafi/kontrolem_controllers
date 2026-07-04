// Copyright (c) 2026 Rahgir Rafi
// Licensed under the MIT License.

#include "lqr_controller/lqr_controller.hpp"

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  lqr_controller::LqrController, controller_interface::ChainableControllerInterface)
