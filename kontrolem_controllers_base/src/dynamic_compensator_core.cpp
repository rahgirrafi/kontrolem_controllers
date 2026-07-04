// Copyright (c) 2026 Rahgir Rafi
// Licensed under the MIT License.

#include "kontrolem_controllers_base/dynamic_compensator_core.hpp"

#include <stdexcept>
#include <string>

namespace kontrolem_controllers_base
{

void DynamicCompensatorCore::configure(
  const Eigen::MatrixXd & A, const Eigen::MatrixXd & B, const Eigen::MatrixXd & C,
  const Eigen::MatrixXd & D, const Eigen::VectorXd & u_eq, double dt)
{
  if (dt <= 0.0) {
    throw std::runtime_error(
      "DynamicCompensatorCore: dt must be > 0, got " + std::to_string(dt));
  }
  const Eigen::Index n = A.rows();
  const double alpha = dt / 2.0;

  const Eigen::MatrixXd ima = Eigen::MatrixXd::Identity(n, n) - alpha * A;
  const Eigen::FullPivLU<Eigen::MatrixXd> lu(ima);
  if (!lu.isInvertible()) {
    throw std::runtime_error(
      "DynamicCompensatorCore: (I - dt/2*ctrl_A) is singular at dt=" + std::to_string(dt) +
      " - the compensator cannot be Tustin-discretized at this rate");
  }
  const Eigen::MatrixXd M = lu.inverse();

  Ad_ = M * (Eigen::MatrixXd::Identity(n, n) + alpha * A);
  Bd_ = M * B * dt;
  Cd_ = C * M;
  Dd_ = D + alpha * C * M * B;
  u_eq_ = u_eq;
  dt_ = dt;

  xi_.setZero(n);
  xi_next_.resize(n);
  u_.resize(C.rows());
  u_ = u_eq_;
}

const Eigen::VectorXd & DynamicCompensatorCore::step(
  const Eigen::Ref<const Eigen::VectorXd> & y)
{
  u_ = u_eq_;
  u_.noalias() += Cd_ * xi_;
  u_.noalias() += Dd_ * y;
  xi_next_.noalias() = Ad_ * xi_;
  xi_next_.noalias() += Bd_ * y;
  xi_.swap(xi_next_);
  return u_;
}

}  // namespace kontrolem_controllers_base
