// Copyright (c) 2026 Rahgir Rafi
// Licensed under the MIT License.
//
// Proves the pluginlib export: the controller_manager can find and load
// lqr_controller/LqrController by type from a running instance.

#include <gtest/gtest.h>

#include <memory>

#include "controller_manager/controller_manager.hpp"
#include "hardware_interface/resource_manager.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"

TEST(TestLoadLqrController, load_controller)
{
  rclcpp::init(0, nullptr);

  // An empty resource manager is enough: load_controller only exercises the
  // pluginlib export, not the hardware, so we avoid pulling in a hardware
  // plugin just to prove the controller class is discoverable.
  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  controller_manager::ControllerManager cm(
    std::make_unique<hardware_interface::ResourceManager>(),
    executor, "test_controller_manager");

  ASSERT_NE(
    cm.load_controller("test_lqr_controller", "lqr_controller/LqrController"), nullptr);

  rclcpp::shutdown();
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
