// Copyright (c) 2026 Rahgir Rafi
// Licensed under the MIT License.

#include <gtest/gtest.h>

#include <Eigen/Dense>
#include <stdexcept>

#include "kontrolem_controllers_base/dynamic_compensator_core.hpp"
#include "kontrolem_controllers_base/static_gain_core.hpp"

namespace kcb = kontrolem_controllers_base;

TEST(StaticGainCore, ComputesLaw)
{
  Eigen::MatrixXd K(1, 2);
  K << 2.0, 3.0;
  Eigen::VectorXd u_eq(1);
  u_eq << 0.5;

  kcb::StaticGainCore core;
  core.configure(K, u_eq);

  Eigen::VectorXd x(2), x_ref(2);
  x << 0.1, -0.2;
  x_ref.setZero();

  // u = 0.5 - (2*0.1 + 3*(-0.2)) = 0.5 + 0.4
  EXPECT_NEAR(core.compute(x, x_ref)(0), 0.9, 1e-15);

  // A reference shifts the regulation target.
  x_ref << 0.1, -0.2;
  EXPECT_NEAR(core.compute(x, x_ref)(0), 0.5, 1e-15);
}

TEST(DynamicCompensatorCore, MatchesHandComputedTustin)
{
  // Scalar compensator: xi_dot = -xi + y, u = xi (leaky integrator).
  Eigen::MatrixXd A(1, 1), B(1, 1), C(1, 1), D(1, 1);
  A << -1.0;
  B << 1.0;
  C << 1.0;
  D << 0.0;
  Eigen::VectorXd u_eq(1);
  u_eq << 0.0;
  const double dt = 0.1;

  kcb::DynamicCompensatorCore core;
  core.configure(A, B, C, D, u_eq, dt);

  // Tustin by hand: alpha=0.05, M = 1/1.05.
  const double alpha = dt / 2.0;
  const double M = 1.0 / (1.0 + alpha);
  const double Ad = M * (1.0 - alpha);
  const double Bd = M * dt;
  const double Cd = M;
  const double Dd = alpha * M;

  Eigen::VectorXd y(1);
  y << 1.0;
  double xi = 0.0;
  for (int k = 0; k < 5; ++k) {
    const double expected_u = Cd * xi + Dd * y(0);
    EXPECT_NEAR(core.step(y)(0), expected_u, 1e-14) << "step " << k;
    xi = Ad * xi + Bd * y(0);
  }
}

TEST(DynamicCompensatorCore, ResetZerosState)
{
  Eigen::MatrixXd A(1, 1), B(1, 1), C(1, 1), D(1, 1);
  A << -1.0;
  B << 1.0;
  C << 1.0;
  D << 0.0;
  Eigen::VectorXd u_eq(1);
  u_eq << 0.25;

  kcb::DynamicCompensatorCore core;
  core.configure(A, B, C, D, u_eq, 0.01);

  Eigen::VectorXd y(1);
  y << 1.0;
  core.step(y);
  core.step(y);
  core.reset();

  // After reset, xi = 0 so u = u_eq + Dd*y as on the very first step.
  const double first = core.step(y)(0);
  core.reset();
  EXPECT_DOUBLE_EQ(core.step(y)(0), first);
  EXPECT_NE(first, u_eq(0));  // Dd contributes
}

TEST(DynamicCompensatorCore, AddsUEq)
{
  Eigen::MatrixXd A(1, 1), B(1, 1), C(1, 1), D(1, 1);
  A << -1.0;
  B << 0.0;
  C << 0.0;
  D << 0.0;
  Eigen::VectorXd u_eq(1);
  u_eq << 1.5;

  kcb::DynamicCompensatorCore core;
  core.configure(A, B, C, D, u_eq, 0.01);
  Eigen::VectorXd y(1);
  y << 3.0;
  EXPECT_DOUBLE_EQ(core.step(y)(0), 1.5);
}

TEST(DynamicCompensatorCore, RejectsNonPositiveDt)
{
  Eigen::MatrixXd A(1, 1), B(1, 1), C(1, 1), D(1, 1);
  A << -1.0;
  B << 1.0;
  C << 1.0;
  D << 0.0;
  Eigen::VectorXd u_eq(1);
  u_eq << 0.0;

  kcb::DynamicCompensatorCore core;
  EXPECT_THROW(core.configure(A, B, C, D, u_eq, 0.0), std::runtime_error);
  EXPECT_THROW(core.configure(A, B, C, D, u_eq, -0.01), std::runtime_error);
}

TEST(DynamicCompensatorCore, RejectsSingularTustin)
{
  // (I - dt/2 * A) singular when A = 2/dt.
  const double dt = 0.1;
  Eigen::MatrixXd A(1, 1), B(1, 1), C(1, 1), D(1, 1);
  A << 2.0 / dt;
  B << 1.0;
  C << 1.0;
  D << 0.0;
  Eigen::VectorXd u_eq(1);
  u_eq << 0.0;

  kcb::DynamicCompensatorCore core;
  EXPECT_THROW(core.configure(A, B, C, D, u_eq, dt), std::runtime_error);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
