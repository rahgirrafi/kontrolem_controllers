// Copyright (c) 2026 Rahgir Rafi
// Licensed under the MIT License.

#ifndef KONTROLEM_CONTROLLERS_BASE__VALIDITY_GUARD_HPP_
#define KONTROLEM_CONTROLLERS_BASE__VALIDITY_GUARD_HPP_

#include <Eigen/Dense>
#include <limits>

namespace kontrolem_controllers_base
{

/// What to do when the state leaves the linearization validity region.
enum class SafeAction
{
  kHoldUEq,      ///< command the equilibrium feedforward u_eq
  kZeroCommand,  ///< command zero effort
  kDeactivate,   ///< command u_eq and report an error so the controller
                 ///< manager deactivates the controller
};

/// Bounds check on the deviation state: the exported gains are only valid
/// near the linearization point, and commanding from an invalid
/// linearization causes violent motion on hardware.
///
/// configure() allocates; check() is allocation-free.
class ValidityGuard
{
public:
  static constexpr double kUnbounded = std::numeric_limits<double>::infinity();

  /// q_dev_max: per-joint bound on |q - q_eq| (kUnbounded disables a joint).
  /// qd_max: global velocity bound, <= 0 disables it.
  void configure(const Eigen::VectorXd & q_dev_max, double qd_max)
  {
    q_dev_max_ = q_dev_max;
    qd_max_ = qd_max > 0.0 ? qd_max : kUnbounded;
  }

  /// True while the deviation state is inside the validity region.
  bool check(
    const Eigen::Ref<const Eigen::VectorXd> & q_dev,
    const Eigen::Ref<const Eigen::VectorXd> & qd) const
  {
    for (Eigen::Index i = 0; i < q_dev.size(); ++i) {
      if (std::abs(q_dev(i)) > q_dev_max_(i) || std::abs(qd(i)) > qd_max_) {
        return false;
      }
    }
    return true;
  }

  const Eigen::VectorXd & q_dev_max() const { return q_dev_max_; }
  double qd_max() const { return qd_max_; }

private:
  Eigen::VectorXd q_dev_max_;
  double qd_max_{kUnbounded};
};

}  // namespace kontrolem_controllers_base

#endif  // KONTROLEM_CONTROLLERS_BASE__VALIDITY_GUARD_HPP_
