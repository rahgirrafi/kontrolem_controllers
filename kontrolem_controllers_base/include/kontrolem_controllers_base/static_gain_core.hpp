// Copyright (c) 2026 Rahgir Rafi
// Licensed under the MIT License.

#ifndef KONTROLEM_CONTROLLERS_BASE__STATIC_GAIN_CORE_HPP_
#define KONTROLEM_CONTROLLERS_BASE__STATIC_GAIN_CORE_HPP_

#include <Eigen/Dense>

namespace kontrolem_controllers_base
{

/// Static state-feedback law u = u_eq - K * (x - x_ref).
///
/// configure() allocates; compute() is allocation-free and safe to call
/// from the realtime update loop.
class StaticGainCore
{
public:
  void configure(const Eigen::MatrixXd & K, const Eigen::VectorXd & u_eq)
  {
    K_ = K;
    u_eq_ = u_eq;
    x_err_.resize(K.cols());
    u_.resize(K.rows());
    u_ = u_eq_;
  }

  /// x and x_ref are deviation states [q - q_eq, qdot], length 2*n_joints.
  const Eigen::VectorXd & compute(
    const Eigen::Ref<const Eigen::VectorXd> & x, const Eigen::Ref<const Eigen::VectorXd> & x_ref)
  {
    x_err_ = x - x_ref;
    u_ = u_eq_;
    u_.noalias() -= K_ * x_err_;
    return u_;
  }

  const Eigen::VectorXd & command() const { return u_; }
  /// Last state error (x - x_ref), deviation coordinates, length 2*n_joints.
  const Eigen::VectorXd & error() const { return x_err_; }
  Eigen::Index n_states() const { return K_.cols(); }
  Eigen::Index n_inputs() const { return K_.rows(); }

private:
  Eigen::MatrixXd K_;
  Eigen::VectorXd u_eq_;
  Eigen::VectorXd x_err_;
  Eigen::VectorXd u_;
};

}  // namespace kontrolem_controllers_base

#endif  // KONTROLEM_CONTROLLERS_BASE__STATIC_GAIN_CORE_HPP_
