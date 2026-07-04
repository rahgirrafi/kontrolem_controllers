// Copyright (c) 2026 Rahgir Rafi
// Licensed under the MIT License.
//
// Functional test of the full LQR controller plumbing on a set of hand-built
// interfaces: load the real artifact, activate, feed a known joint state, and
// check the effort command written to the command interfaces equals
// u_eq - K x_dev (with the default regulate-to-equilibrium reference).

#include <gtest/gtest.h>

#include <Eigen/Dense>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "kontrolem_controllers_base/artifact.hpp"
#include "lqr_controller/lqr_controller.hpp"
#include "rclcpp/rclcpp.hpp"

namespace kcb = kontrolem_controllers_base;

static std::string artifact_path(const std::string & name)
{
  return std::string(TEST_ARTIFACT_DIR) + "/" + name;
}

class LqrControllerTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
};

TEST_F(LqrControllerTest, EmitsStateFeedbackCommand)
{
  const std::string path = artifact_path("lqr_ros2_control.yaml");
  const auto artifact = kcb::load_artifact(path);

  lqr_controller::LqrController controller;
  auto node_options = rclcpp::NodeOptions();
  node_options.parameter_overrides({rclcpp::Parameter("artifact_path", path)});
  ASSERT_EQ(
    controller.init("lqr_controller", "", node_options),
    controller_interface::return_type::OK);

  ASSERT_EQ(
    controller.on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  // The controller manager exports reference interfaces after configure; do
  // the same here so reference_interfaces_ is sized before activation.
  const auto reference_interfaces = controller.export_reference_interfaces();
  EXPECT_EQ(reference_interfaces.size(), 2 * artifact.joint_names.size());

  // Joint order matches the artifact: cart_joint, joint1, joint2.
  const std::vector<std::string> joints = artifact.joint_names;
  const std::vector<std::string> actuated = artifact.actuated_joint_names;

  // Backing storage for the state/command interfaces.
  std::vector<double> positions{0.05, 0.02, -0.03};
  std::vector<double> velocities{0.10, -0.05, 0.02};
  std::vector<double> commands(actuated.size(), 0.0);

  std::vector<hardware_interface::StateInterface> state_handles;
  for (std::size_t i = 0; i < joints.size(); ++i) {
    state_handles.emplace_back(joints[i], "position", &positions[i]);
  }
  for (std::size_t i = 0; i < joints.size(); ++i) {
    state_handles.emplace_back(joints[i], "velocity", &velocities[i]);
  }
  std::vector<hardware_interface::CommandInterface> command_handles;
  for (std::size_t i = 0; i < actuated.size(); ++i) {
    command_handles.emplace_back(actuated[i], "effort", &commands[i]);
  }

  std::vector<hardware_interface::LoanedStateInterface> loaned_states;
  for (auto & h : state_handles) {
    loaned_states.emplace_back(h);
  }
  std::vector<hardware_interface::LoanedCommandInterface> loaned_commands;
  for (auto & h : command_handles) {
    loaned_commands.emplace_back(h);
  }
  controller.assign_interfaces(std::move(loaned_commands), std::move(loaned_states));

  ASSERT_EQ(
    controller.on_activate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  ASSERT_EQ(
    controller.update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  // Reference defaults regulate to q_eq, so x_ref_dev = 0 and u = u_eq - K x.
  Eigen::VectorXd x_dev(2 * joints.size());
  for (std::size_t i = 0; i < joints.size(); ++i) {
    x_dev(static_cast<Eigen::Index>(i)) =
      positions[i] - artifact.q_eq(static_cast<Eigen::Index>(i));
    x_dev(static_cast<Eigen::Index>(joints.size() + i)) = velocities[i];
  }
  const Eigen::VectorXd expected = artifact.u_eq - artifact.K * x_dev;

  ASSERT_EQ(commands.size(), static_cast<std::size_t>(expected.size()));
  for (std::size_t i = 0; i < commands.size(); ++i) {
    EXPECT_NEAR(commands[i], expected(static_cast<Eigen::Index>(i)), 1e-9)
      << "actuated joint " << actuated[i];
  }

  controller.release_interfaces();
  EXPECT_EQ(
    controller.on_deactivate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);
}

TEST_F(LqrControllerTest, RejectsDynamicCompensatorArtifact)
{
  // An LQG artifact carries a dynamic compensator, not a static gain; the LQR
  // plugin's controller_type check must refuse it at configure time.
  const std::string path = artifact_path("lqg_ros2_control.yaml");

  lqr_controller::LqrController controller;
  auto node_options = rclcpp::NodeOptions();
  node_options.parameter_overrides({rclcpp::Parameter("artifact_path", path)});
  ASSERT_EQ(
    controller.init("lqr_controller_reject", "", node_options),
    controller_interface::return_type::OK);

  EXPECT_EQ(
    controller.on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::ERROR);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
