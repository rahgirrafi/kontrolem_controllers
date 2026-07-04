// Copyright (c) 2026 Rahgir Rafi
// Licensed under the MIT License.
//
// Functional test of the full H-infinity controller plumbing: load the real
// compensator artifact (which uses position AND velocity outputs), activate
// at a known update rate, drive a short sequence of joint states, and check
// the emitted effort command matches a reference DynamicCompensatorCore
// stepped on the same measured output deviations.

#include <gtest/gtest.h>

#include <Eigen/Dense>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "hinf_controller/hinf_controller.hpp"
#include "kontrolem_controllers_base/artifact.hpp"
#include "kontrolem_controllers_base/dynamic_compensator_core.hpp"
#include "rclcpp/rclcpp.hpp"

namespace kcb = kontrolem_controllers_base;

static std::string artifact_path(const std::string & name)
{
  return std::string(TEST_ARTIFACT_DIR) + "/" + name;
}

class HinfControllerTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
};

TEST_F(HinfControllerTest, TracksReferenceCompensator)
{
  constexpr int kRate = 100;  // Hz -> dt = 0.01, matches the discretization
  const std::string path = artifact_path("hinf_ros2_control.yaml");
  const auto artifact = kcb::load_artifact(path);
  ASSERT_TRUE(artifact.has_dynamic_compensator);
  ASSERT_FALSE(artifact.output_specs.empty());

  hinf_controller::HinfController controller;
  auto node_options = rclcpp::NodeOptions();
  node_options.parameter_overrides({
    rclcpp::Parameter("artifact_path", path),
    rclcpp::Parameter("update_rate", kRate),
    // This artifact commands large velocity-feedback effort; keep the guard
    // from tripping on the test states below.
    rclcpp::Parameter("validity.q_dev_max_default", 1.0),
    rclcpp::Parameter("validity.qd_max", 10.0),
  });
  ASSERT_EQ(
    controller.init("hinf_controller", "", node_options),
    controller_interface::return_type::OK);
  ASSERT_EQ(
    controller.on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  const auto reference_interfaces = controller.export_reference_interfaces();
  ASSERT_EQ(reference_interfaces.size(), artifact.output_specs.size());

  const std::vector<std::string> joints = artifact.joint_names;
  std::vector<double> positions(joints.size(), 0.0);
  std::vector<double> velocities(joints.size(), 0.0);
  std::vector<double> commands(artifact.actuated_joint_names.size(), 0.0);

  std::vector<hardware_interface::StateInterface> state_handles;
  for (std::size_t i = 0; i < joints.size(); ++i) {
    state_handles.emplace_back(joints[i], "position", &positions[i]);
  }
  for (std::size_t i = 0; i < joints.size(); ++i) {
    state_handles.emplace_back(joints[i], "velocity", &velocities[i]);
  }
  std::vector<hardware_interface::CommandInterface> command_handles;
  for (std::size_t i = 0; i < artifact.actuated_joint_names.size(); ++i) {
    command_handles.emplace_back(artifact.actuated_joint_names[i], "effort", &commands[i]);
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

  kcb::DynamicCompensatorCore reference_core;
  reference_core.configure(
    artifact.ctrl_A, artifact.ctrl_B, artifact.ctrl_C, artifact.ctrl_D, artifact.u_eq,
    1.0 / static_cast<double>(kRate));
  reference_core.reset();

  const double positions_seq[3][3] = {
    {0.02, 0.01, -0.01},
    {0.03, -0.02, 0.00},
    {-0.01, 0.02, 0.01},
  };
  const double velocities_seq[3][3] = {
    {0.10, -0.05, 0.02},
    {-0.08, 0.03, -0.01},
    {0.05, 0.04, 0.00},
  };

  const Eigen::Index n = artifact.n_joints();
  for (int s = 0; s < 3; ++s) {
    for (std::size_t i = 0; i < joints.size(); ++i) {
      positions[i] = positions_seq[s][i];
      velocities[i] = velocities_seq[s][i];
    }

    ASSERT_EQ(
      controller.update(rclcpp::Time(0), rclcpp::Duration::from_seconds(1.0 / kRate)),
      controller_interface::return_type::OK);

    Eigen::VectorXd y_err(artifact.n_outputs());
    for (std::size_t k = 0; k < artifact.output_specs.size(); ++k) {
      const auto & spec = artifact.output_specs[k];
      const auto j = static_cast<std::size_t>(spec.joint_index);
      y_err(static_cast<Eigen::Index>(k)) =
        spec.velocity ? velocities[j] : (positions[j] - artifact.q_eq(spec.joint_index));
    }
    const Eigen::VectorXd expected = reference_core.step(y_err);

    ASSERT_EQ(commands.size(), static_cast<std::size_t>(expected.size()));
    for (std::size_t i = 0; i < commands.size(); ++i) {
      EXPECT_NEAR(commands[i], expected(static_cast<Eigen::Index>(i)), 1e-9)
        << "step " << s << ", actuated joint " << artifact.actuated_joint_names[i];
    }
  }
  (void)n;

  controller.release_interfaces();
  EXPECT_EQ(
    controller.on_deactivate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);
}

TEST_F(HinfControllerTest, RejectsStaticGainArtifact)
{
  const std::string path = artifact_path("lqr_ros2_control.yaml");

  hinf_controller::HinfController controller;
  auto node_options = rclcpp::NodeOptions();
  node_options.parameter_overrides({
    rclcpp::Parameter("artifact_path", path),
    rclcpp::Parameter("update_rate", 100),
  });
  ASSERT_EQ(
    controller.init("hinf_controller_reject", "", node_options),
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
