// Copyright (c) 2026 Rahgir Rafi
// Licensed under the MIT License.

#include <gtest/gtest.h>

#include <Eigen/Dense>

#include "kontrolem_controllers_base/validity_guard.hpp"

namespace kcb = kontrolem_controllers_base;

TEST(ValidityGuard, PassesInsideRegion)
{
  kcb::ValidityGuard guard;
  Eigen::VectorXd bounds(2);
  bounds << 0.5, 0.3;
  guard.configure(bounds, 0.0);

  Eigen::VectorXd q_dev(2), qd(2);
  q_dev << 0.4, -0.29;
  qd << 100.0, -100.0;  // velocity guard disabled
  EXPECT_TRUE(guard.check(q_dev, qd));
}

TEST(ValidityGuard, TripsOnPositionBound)
{
  kcb::ValidityGuard guard;
  Eigen::VectorXd bounds(2);
  bounds << 0.5, 0.3;
  guard.configure(bounds, 0.0);

  Eigen::VectorXd q_dev(2), qd(2);
  qd.setZero();
  q_dev << 0.51, 0.0;
  EXPECT_FALSE(guard.check(q_dev, qd));
  q_dev << 0.0, -0.31;
  EXPECT_FALSE(guard.check(q_dev, qd));
}

TEST(ValidityGuard, TripsOnVelocityBound)
{
  kcb::ValidityGuard guard;
  Eigen::VectorXd bounds(2);
  bounds << 1.0, 1.0;
  guard.configure(bounds, 2.0);

  Eigen::VectorXd q_dev(2), qd(2);
  q_dev.setZero();
  qd << 0.0, 2.1;
  EXPECT_FALSE(guard.check(q_dev, qd));
  qd << -1.9, 0.0;
  EXPECT_TRUE(guard.check(q_dev, qd));
}

TEST(ValidityGuard, UnboundedJointNeverTrips)
{
  kcb::ValidityGuard guard;
  Eigen::VectorXd bounds(2);
  bounds << kcb::ValidityGuard::kUnbounded, 0.1;
  guard.configure(bounds, 0.0);

  Eigen::VectorXd q_dev(2), qd(2);
  qd.setZero();
  q_dev << 1e9, 0.05;
  EXPECT_TRUE(guard.check(q_dev, qd));
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
