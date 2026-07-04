// Copyright (c) 2026 Rahgir Rafi
// Licensed under the MIT License.
//
// Realtime-safety check: the per-cycle path (guard check + law computation)
// must not touch the heap. Global operator new/delete are instrumented and
// asserted quiet across many cycles on the real artifacts.

#include <gtest/gtest.h>

#include <Eigen/Dense>
#include <atomic>
#include <cstdlib>
#include <new>
#include <string>

#include "kontrolem_controllers_base/artifact.hpp"
#include "kontrolem_controllers_base/dynamic_compensator_core.hpp"
#include "kontrolem_controllers_base/static_gain_core.hpp"
#include "kontrolem_controllers_base/validity_guard.hpp"

static std::atomic<bool> g_counting{false};
static std::atomic<std::size_t> g_allocations{0};

void * operator new(std::size_t size)
{
  if (g_counting.load(std::memory_order_relaxed)) {
    g_allocations.fetch_add(1, std::memory_order_relaxed);
  }
  if (void * ptr = std::malloc(size)) {
    return ptr;
  }
  throw std::bad_alloc();
}

void operator delete(void * ptr) noexcept { std::free(ptr); }
void operator delete(void * ptr, std::size_t) noexcept { std::free(ptr); }

namespace kcb = kontrolem_controllers_base;

static std::string artifact_path(const std::string & name)
{
  return std::string(TEST_ARTIFACT_DIR) + "/" + name;
}

class AllocationCounter
{
public:
  AllocationCounter()
  {
    g_allocations.store(0);
    g_counting.store(true);
  }
  ~AllocationCounter() { g_counting.store(false); }
  std::size_t count() const { return g_allocations.load(); }
};

TEST(RtAllocation, StaticGainCycleIsAllocationFree)
{
  const auto artifact = kcb::load_artifact(artifact_path("lqr_ros2_control.yaml"));
  kcb::StaticGainCore core;
  core.configure(artifact.K, artifact.u_eq);

  kcb::ValidityGuard guard;
  guard.configure(Eigen::VectorXd::Constant(artifact.n_joints(), 0.5), 10.0);

  Eigen::VectorXd x = Eigen::VectorXd::Constant(artifact.n_states(), 0.01);
  Eigen::VectorXd x_ref = Eigen::VectorXd::Zero(artifact.n_states());
  double sink = 0.0;

  // Warm-up cycle outside the counted region.
  guard.check(x.head(artifact.n_joints()), x.tail(artifact.n_joints()));
  sink += core.compute(x, x_ref)(0);

  AllocationCounter counter;
  for (int k = 0; k < 10000; ++k) {
    const bool ok = guard.check(x.head(artifact.n_joints()), x.tail(artifact.n_joints()));
    ASSERT_TRUE(ok);
    sink += core.compute(x, x_ref)(0);
  }
  EXPECT_EQ(counter.count(), 0u) << "static-gain cycle allocated on the heap";
  EXPECT_TRUE(std::isfinite(sink));
}

TEST(RtAllocation, DynamicCompensatorCycleIsAllocationFree)
{
  const auto artifact = kcb::load_artifact(artifact_path("lqg_ros2_control.yaml"));
  kcb::DynamicCompensatorCore core;
  core.configure(
    artifact.ctrl_A, artifact.ctrl_B, artifact.ctrl_C, artifact.ctrl_D, artifact.u_eq, 0.01);

  Eigen::VectorXd y = Eigen::VectorXd::Constant(artifact.n_outputs(), 0.02);
  double sink = 0.0;

  core.reset();
  sink += core.step(y)(0);  // warm-up

  AllocationCounter counter;
  for (int k = 0; k < 10000; ++k) {
    // The compensator itself may be an unstable system (normal for LQG on an
    // unstable plant); reset periodically as a closed loop would keep it
    // bounded, so the finiteness check below stays meaningful.
    if (k % 100 == 0) {
      core.reset();
    }
    sink += core.step(y)(0);
  }
  EXPECT_EQ(counter.count(), 0u) << "compensator cycle allocated on the heap";
  EXPECT_TRUE(std::isfinite(sink));
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
