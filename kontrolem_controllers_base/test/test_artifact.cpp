// Copyright (c) 2026 Rahgir Rafi
// Licensed under the MIT License.

#include <gtest/gtest.h>

#include <stdexcept>
#include <string>

#include "kontrolem_controllers_base/artifact.hpp"

namespace kcb = kontrolem_controllers_base;

static std::string artifact_path(const std::string & name)
{
  return std::string(TEST_ARTIFACT_DIR) + "/" + name;
}

TEST(ArtifactLoader, LoadsLqrStaticGain)
{
  const auto a = kcb::load_artifact(artifact_path("lqr_ros2_control.yaml"));

  EXPECT_EQ(a.schema_version, 1);
  EXPECT_EQ(a.controller_type, "lqr");
  ASSERT_EQ(a.joint_names.size(), 3u);
  EXPECT_EQ(a.joint_names[0], "cart_joint");
  EXPECT_EQ(a.joint_names[1], "joint1");
  EXPECT_EQ(a.joint_names[2], "joint2");
  // Underactuated: only the cart is driven; both pendulum joints are passive.
  ASSERT_EQ(a.actuated_joint_names.size(), 1u);
  EXPECT_EQ(a.actuated_joint_names[0], "cart_joint");
  EXPECT_EQ(a.q_eq.size(), 3);
  EXPECT_EQ(a.u_eq.size(), 1);

  EXPECT_TRUE(a.has_static_gain);
  EXPECT_FALSE(a.has_dynamic_compensator);
  EXPECT_EQ(a.K.rows(), 1);
  EXPECT_EQ(a.K.cols(), 6);
  EXPECT_TRUE(a.validity_region.empty());

  // All three joints carry position encoders, so all three are measured.
  ASSERT_EQ(a.output_specs.size(), 3u);
  EXPECT_EQ(a.output_specs[0].joint_index, 0);
  EXPECT_FALSE(a.output_specs[0].velocity);
}

TEST(ArtifactLoader, LoadsLqgDynamicCompensator)
{
  const auto a = kcb::load_artifact(artifact_path("lqg_ros2_control.yaml"));

  EXPECT_EQ(a.controller_type, "lqg");
  EXPECT_FALSE(a.has_static_gain);
  EXPECT_TRUE(a.has_dynamic_compensator);
  EXPECT_EQ(a.ctrl_A.rows(), 6);
  EXPECT_EQ(a.ctrl_A.cols(), 6);
  EXPECT_EQ(a.ctrl_B.cols(), 3);   // position of all three joints
  EXPECT_EQ(a.ctrl_C.rows(), 1);   // single actuated joint (cart)
  EXPECT_EQ(a.ctrl_D.rows(), 1);
  EXPECT_EQ(a.ctrl_D.cols(), 3);
}

TEST(ArtifactLoader, LoadsHinfWithVelocityOutputs)
{
  const auto a = kcb::load_artifact(artifact_path("hinf_ros2_control.yaml"));

  EXPECT_EQ(a.controller_type, "hinf");
  EXPECT_TRUE(a.has_dynamic_compensator);
  // Three positions then three velocities: [cart.q, joint1.q, joint2.q,
  // cart.qd, joint1.qd, joint2.qd].
  ASSERT_EQ(a.output_names.size(), 6u);
  EXPECT_FALSE(a.output_specs[0].velocity);
  EXPECT_FALSE(a.output_specs[2].velocity);      // joint2.q
  EXPECT_TRUE(a.output_specs[3].velocity);       // cart_joint.qd
  EXPECT_EQ(a.output_specs[3].joint_index, 0);
  EXPECT_EQ(a.ctrl_B.cols(), 6);
}

TEST(ArtifactLoader, LoadsOptionalValidityRegion)
{
  const auto a = kcb::load_artifact(artifact_path("lqr_with_validity_ros2_control.yaml"));

  ASSERT_EQ(a.validity_region.size(), 3u);
  EXPECT_DOUBLE_EQ(a.validity_region.at("cart_joint"), 0.5);
  EXPECT_DOUBLE_EQ(a.validity_region.at("joint1"), 0.3);
}

TEST(ArtifactLoader, RejectsWrongSchemaVersion)
{
  EXPECT_THROW(
    kcb::load_artifact_from_string(R"(
schema_version: 2
controller_type: lqr
joint_names: [a]
q_eq: [0.0]
actuated_joint_names: [a]
u_eq: [0.0]
output_names: []
K: [[1.0, 0.0]]
)"),
    std::runtime_error);
}

TEST(ArtifactLoader, RejectsMissingField)
{
  EXPECT_THROW(
    kcb::load_artifact_from_string(R"(
schema_version: 1
controller_type: lqr
joint_names: [a]
actuated_joint_names: [a]
u_eq: [0.0]
output_names: []
K: [[1.0, 0.0]]
)"),
    std::runtime_error);
}

TEST(ArtifactLoader, RejectsBothGainAndCompensator)
{
  EXPECT_THROW(
    kcb::load_artifact_from_string(R"(
schema_version: 1
controller_type: lqr
joint_names: [a]
q_eq: [0.0]
actuated_joint_names: [a]
u_eq: [0.0]
output_names: [a.q]
K: [[1.0, 0.0]]
ctrl_A: [[0.0]]
ctrl_B: [[1.0]]
ctrl_C: [[1.0]]
ctrl_D: [[0.0]]
)"),
    std::runtime_error);
}

TEST(ArtifactLoader, RejectsNeitherGainNorCompensator)
{
  EXPECT_THROW(
    kcb::load_artifact_from_string(R"(
schema_version: 1
controller_type: lqr
joint_names: [a]
q_eq: [0.0]
actuated_joint_names: [a]
u_eq: [0.0]
output_names: []
)"),
    std::runtime_error);
}

TEST(ArtifactLoader, RejectsBadGainShape)
{
  // K must be n_actuated x 2*n_joints = 1x2.
  EXPECT_THROW(
    kcb::load_artifact_from_string(R"(
schema_version: 1
controller_type: lqr
joint_names: [a]
q_eq: [0.0]
actuated_joint_names: [a]
u_eq: [0.0]
output_names: []
K: [[1.0, 0.0, 0.0]]
)"),
    std::runtime_error);
}

TEST(ArtifactLoader, RejectsUnknownOutputJoint)
{
  EXPECT_THROW(
    kcb::load_artifact_from_string(R"(
schema_version: 1
controller_type: lqg
joint_names: [a]
q_eq: [0.0]
actuated_joint_names: [a]
u_eq: [0.0]
output_names: [ghost.q]
ctrl_A: [[0.0]]
ctrl_B: [[1.0]]
ctrl_C: [[1.0]]
ctrl_D: [[0.0]]
)"),
    std::runtime_error);
}

TEST(ArtifactLoader, RejectsActuatedJointNotInJointNames)
{
  EXPECT_THROW(
    kcb::load_artifact_from_string(R"(
schema_version: 1
controller_type: lqr
joint_names: [a]
q_eq: [0.0]
actuated_joint_names: [b]
u_eq: [0.0]
output_names: []
K: [[1.0, 0.0]]
)"),
    std::runtime_error);
}

TEST(ArtifactLoader, IgnoresUnknownKeysAndInfo)
{
  const auto a = kcb::load_artifact_from_string(R"(
schema_version: 1
controller_type: lqr
joint_names: [a]
q_eq: [0.0]
actuated_joint_names: [a]
u_eq: [0.0]
output_names: []
K: [[1.0, 0.0]]
info: {gamma: 2.5}
some_future_field: hello
)");
  EXPECT_TRUE(a.has_static_gain);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
