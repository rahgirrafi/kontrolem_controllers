// Copyright (c) 2026 Rahgir Rafi
// Licensed under the MIT License.
//
// Verifies the opt-in ~/diagnostics feed added to the controller base: with
// publish_diagnostics:=true the controller publishes a std_msgs/Float64MultiArray
// whose MultiArrayLayout names each field section, and the values match the
// control law. With the parameter off (default), no diagnostics publisher exists.

#include <gtest/gtest.h>

#include <Eigen/Dense>
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "kontrolem_controllers_base/artifact.hpp"
#include "lqr_controller/lqr_controller.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/string.hpp"

namespace kcb = kontrolem_controllers_base;

static std::string artifact_path(const std::string & name)
{
  return std::string(TEST_ARTIFACT_DIR) + "/" + name;
}

// (offset, size) of a named section by walking the layout in order.
static std::pair<std::size_t, std::size_t> section(
  const std_msgs::msg::MultiArrayLayout & layout, const std::string & label)
{
  std::size_t off = 0;
  for (const auto & dim : layout.dim) {
    if (dim.label == label) {
      return {off, dim.size};
    }
    off += dim.size;
  }
  return {off, 0};
}

class LqrDiagnosticsTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  // Fixed backing storage so the loaned interfaces outlive the update calls.
  std::vector<double> positions{0.05, 0.02, -0.03};
  std::vector<double> velocities{0.10, -0.05, 0.02};
  std::vector<double> commands;

  void configure_and_activate(
    lqr_controller::LqrController & controller, const std::string & name, bool publish_diag,
    const kcb::Artifact & artifact, std::vector<hardware_interface::StateInterface> & states,
    std::vector<hardware_interface::CommandInterface> & cmds,
    std::vector<hardware_interface::LoanedStateInterface> & loaned_states,
    std::vector<hardware_interface::LoanedCommandInterface> & loaned_cmds)
  {
    auto opts = rclcpp::NodeOptions();
    opts.parameter_overrides({
      rclcpp::Parameter("artifact_path", artifact_path("lqr_ros2_control.yaml")),
      rclcpp::Parameter("publish_diagnostics", publish_diag),
    });
    ASSERT_EQ(controller.init(name, "", opts), controller_interface::return_type::OK);
    ASSERT_EQ(
      controller.on_configure(rclcpp_lifecycle::State()),
      controller_interface::CallbackReturn::SUCCESS);
    controller.export_reference_interfaces();

    commands.assign(artifact.actuated_joint_names.size(), 0.0);
    for (std::size_t i = 0; i < artifact.joint_names.size(); ++i) {
      states.emplace_back(artifact.joint_names[i], "position", &positions[i]);
    }
    for (std::size_t i = 0; i < artifact.joint_names.size(); ++i) {
      states.emplace_back(artifact.joint_names[i], "velocity", &velocities[i]);
    }
    for (std::size_t i = 0; i < artifact.actuated_joint_names.size(); ++i) {
      cmds.emplace_back(artifact.actuated_joint_names[i], "effort", &commands[i]);
    }
    for (auto & h : states) {
      loaned_states.emplace_back(h);
    }
    for (auto & h : cmds) {
      loaned_cmds.emplace_back(h);
    }
    controller.assign_interfaces(std::move(loaned_cmds), std::move(loaned_states));
    ASSERT_EQ(
      controller.on_activate(rclcpp_lifecycle::State()),
      controller_interface::CallbackReturn::SUCCESS);
  }
};

TEST_F(LqrDiagnosticsTest, PublishesLabeledDiagnostics)
{
  const auto artifact = kcb::load_artifact(artifact_path("lqr_ros2_control.yaml"));

  lqr_controller::LqrController controller;
  std::vector<hardware_interface::StateInterface> states;
  std::vector<hardware_interface::CommandInterface> cmds;
  std::vector<hardware_interface::LoanedStateInterface> loaned_states;
  std::vector<hardware_interface::LoanedCommandInterface> loaned_cmds;
  configure_and_activate(
    controller, "lqr_diag", true, artifact, states, cmds, loaned_states, loaned_cmds);

  auto listener = std::make_shared<rclcpp::Node>("diag_listener");
  std_msgs::msg::Float64MultiArray last;
  bool got = false;
  auto sub = listener->create_subscription<std_msgs::msg::Float64MultiArray>(
    "/lqr_diag/diagnostics", rclcpp::SystemDefaultsQoS(),
    [&](const std_msgs::msg::Float64MultiArray::SharedPtr msg)
    {
      last = *msg;
      got = true;
    });

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!got && std::chrono::steady_clock::now() < deadline) {
    ASSERT_EQ(
      controller.update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
      controller_interface::return_type::OK);
    rclcpp::spin_some(listener);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_TRUE(got) << "no message on /lqr_diag/diagnostics within 5 s";

  // Layout names every section; sizes match the single-input LQR artifact.
  const auto & L = last.layout;
  const auto n = static_cast<std::size_t>(artifact.n_joints());          // 3
  const auto m = artifact.actuated_joint_names.size();                   // 1
  EXPECT_EQ(section(L, "time").second, 1u);
  EXPECT_EQ(section(L, "timing").second, 4u);
  EXPECT_EQ(section(L, "flags").second, 2u);
  EXPECT_EQ(section(L, "x").second, 2 * n);
  EXPECT_EQ(section(L, "ref").second, 2 * n);   // state feedback: full-state ref
  EXPECT_EQ(section(L, "err").second, 2 * n);
  EXPECT_EQ(section(L, "u").second, m);
  EXPECT_EQ(section(L, "xhat").second, 0u);     // LQR carries no observer

  // flags: valid, safe_action(hold_u_eq=0).
  const auto flags = section(L, "flags");
  EXPECT_DOUBLE_EQ(last.data[flags.first + 0], 1.0);
  EXPECT_DOUBLE_EQ(last.data[flags.first + 1], 0.0);

  // x holds absolute positions (q_eq + measured deviation).
  const auto xs = section(L, "x");
  for (std::size_t i = 0; i < n; ++i) {
    EXPECT_NEAR(last.data[xs.first + i], positions[i], 1e-9) << "joint " << i;
  }

  // u equals the state-feedback command u_eq - K x_dev.
  Eigen::VectorXd x_dev(2 * n);
  for (std::size_t i = 0; i < n; ++i) {
    x_dev(static_cast<Eigen::Index>(i)) =
      positions[i] - artifact.q_eq(static_cast<Eigen::Index>(i));
    x_dev(static_cast<Eigen::Index>(n + i)) = velocities[i];
  }
  const Eigen::VectorXd expected_u = artifact.u_eq - artifact.K * x_dev;
  const auto us = section(L, "u");
  for (std::size_t i = 0; i < m; ++i) {
    EXPECT_NEAR(last.data[us.first + i], expected_u(static_cast<Eigen::Index>(i)), 1e-9);
  }

  // Loop rate is reported and timing is finite.
  const auto tim = section(L, "timing");
  EXPECT_NEAR(last.data[tim.first + 0], 0.01, 1e-9);       // period_s
  EXPECT_NEAR(last.data[tim.first + 2], 100.0, 1e-6);      // rate_hz

  // The latched ~/diagnostics_info carries per-channel labels in joint order.
  std::string info;
  bool got_info = false;
  auto info_sub = listener->create_subscription<std_msgs::msg::String>(
    "/lqr_diag/diagnostics_info", rclcpp::QoS(1).transient_local(),
    [&](const std_msgs::msg::String::SharedPtr m) { info = m->data; got_info = true; });
  const auto idl = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while (!got_info && std::chrono::steady_clock::now() < idl) {
    rclcpp::spin_some(listener);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_TRUE(got_info) << "no latched /lqr_diag/diagnostics_info";
  // State-feedback error labels are "<joint> (pos)" then "<joint> (vel)".
  EXPECT_NE(info.find("cart_joint (pos)"), std::string::npos) << info;
  EXPECT_NE(info.find("joint2 (vel)"), std::string::npos) << info;

  controller.release_interfaces();
}

TEST_F(LqrDiagnosticsTest, NoPublisherWhenDisabled)
{
  const auto artifact = kcb::load_artifact(artifact_path("lqr_ros2_control.yaml"));

  lqr_controller::LqrController controller;
  std::vector<hardware_interface::StateInterface> states;
  std::vector<hardware_interface::CommandInterface> cmds;
  std::vector<hardware_interface::LoanedStateInterface> loaned_states;
  std::vector<hardware_interface::LoanedCommandInterface> loaned_cmds;
  configure_and_activate(
    controller, "lqr_nodiag", false, artifact, states, cmds, loaned_states, loaned_cmds);

  ASSERT_EQ(
    controller.update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  auto probe = std::make_shared<rclcpp::Node>("diag_probe");
  EXPECT_EQ(probe->count_publishers("/lqr_nodiag/diagnostics"), 0u);

  controller.release_interfaces();
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
