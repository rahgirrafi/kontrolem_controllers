// Copyright (c) 2026 Rahgir Rafi
// Licensed under the MIT License.

#ifndef KONTROLEM_CONTROLLERS_BASE__DYNAMIC_COMPENSATOR_CORE_HPP_
#define KONTROLEM_CONTROLLERS_BASE__DYNAMIC_COMPENSATOR_CORE_HPP_

#include <Eigen/Dense>

namespace kontrolem_controllers_base
{

/// Discretized dynamic output-feedback compensator.
///
/// Loads the CONTINUOUS-time compensator (ctrl_A/B/C/D from the export
/// contract) and discretizes it with the Tustin (bilinear) transform at the
/// controller rate, matching scipy.signal.cont2discrete(method='bilinear'):
///
///   alpha = dt/2,  M = (I - alpha*A)^-1
///   Ad = M (I + alpha*A),  Bd = M B dt,  Cd = C M,  Dd = D + alpha*C M B
///
/// Per cycle (allocation-free):  u = u_eq + Cd*xi + Dd*y;  xi <- Ad*xi + Bd*y.
class DynamicCompensatorCore
{
public:
  /// Discretize and allocate. Throws std::runtime_error if dt <= 0 or the
  /// bilinear transform is singular at this rate.
  void configure(
    const Eigen::MatrixXd & A, const Eigen::MatrixXd & B, const Eigen::MatrixXd & C,
    const Eigen::MatrixXd & D, const Eigen::VectorXd & u_eq, double dt);

  /// Zero the compensator state (call on activation).
  void reset() { xi_.setZero(); }

  /// y is the measured output deviation (minus reference), length n_outputs.
  const Eigen::VectorXd & step(const Eigen::Ref<const Eigen::VectorXd> & y);

  const Eigen::VectorXd & command() const { return u_; }
  /// Current compensator/observer state xi (the estimator's internal state).
  const Eigen::VectorXd & state() const { return xi_; }
  Eigen::Index n_state() const { return Ad_.rows(); }
  Eigen::Index n_outputs() const { return Bd_.cols(); }
  Eigen::Index n_inputs() const { return Cd_.rows(); }
  double dt() const { return dt_; }

private:
  Eigen::MatrixXd Ad_, Bd_, Cd_, Dd_;
  Eigen::VectorXd u_eq_;
  Eigen::VectorXd xi_, xi_next_, u_;
  double dt_{0.0};
};

}  // namespace kontrolem_controllers_base

#endif  // KONTROLEM_CONTROLLERS_BASE__DYNAMIC_COMPENSATOR_CORE_HPP_
