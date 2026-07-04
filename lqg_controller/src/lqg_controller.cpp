// Copyright (c) 2026 Rahgir Rafi
// Licensed under the MIT License.

#include "lqg_controller/lqg_controller.hpp"

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  lqg_controller::LqgController, controller_interface::ChainableControllerInterface)
