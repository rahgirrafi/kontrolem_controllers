// Copyright (c) 2026 Rahgir Rafi
// Licensed under the MIT License.
//
// Proves the pluginlib export: the controller_manager can find and load
// lqg_controller/LqgController by type.

#include <gtest/gtest.h>

#include <memory>

#include "controller_manager/controller_manager.hpp"
#include "hardware_interface/resource_manager.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"

TEST(TestLoadLqgController, load_controller)
{
  rclcpp::init(0, nullptr);

  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  controller_manager::ControllerManager cm(
    std::make_unique<hardware_interface::ResourceManager>(),
    executor, "test_controller_manager");

  ASSERT_NE(
    cm.load_controller("test_lqg_controller", "lqg_controller/LqgController"), nullptr);

  rclcpp::shutdown();
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
