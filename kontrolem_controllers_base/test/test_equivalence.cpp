// Copyright (c) 2026 Rahgir Rafi
// Licensed under the MIT License.
//
// Numerical-equivalence tests: the C++ cores must reproduce, on the same
// artifact, the commands computed by the parent repo's Python code
// (see test/artifacts/README.md). These are the tests that catch state or
// output ordering bugs, sign-convention errors, and discretization drift —
// the highest-probability failures in this repo.

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <string>

#include "kontrolem_controllers_base/artifact.hpp"
#include "kontrolem_controllers_base/dynamic_compensator_core.hpp"
#include "kontrolem_controllers_base/static_gain_core.hpp"

namespace kcb = kontrolem_controllers_base;

constexpr double kTolerance = 1e-9;

static std::string artifact_path(const std::string & name)
{
  return std::string(TEST_ARTIFACT_DIR) + "/" + name;
}

static Eigen::VectorXd to_vector(const YAML::Node & node)
{
  Eigen::VectorXd v(node.size());
  for (std::size_t i = 0; i < node.size(); ++i) {
    v(static_cast<Eigen::Index>(i)) = node[i].as<double>();
  }
  return v;
}

TEST(NumericalEquivalence, LqrMatchesPython)
{
  const auto ref = YAML::LoadFile(artifact_path("equivalence_lqr.yaml"));
  const auto artifact = kcb::load_artifact(artifact_path(ref["artifact"].as<std::string>()));
  ASSERT_TRUE(artifact.has_static_gain);

  kcb::StaticGainCore core;
  core.configure(artifact.K, artifact.u_eq);
  const Eigen::VectorXd x_ref = Eigen::VectorXd::Zero(artifact.n_states());

  const auto cases = ref["cases"];
  ASSERT_GT(cases.size(), 0u);
  for (std::size_t i = 0; i < cases.size(); ++i) {
    const Eigen::VectorXd x = to_vector(cases[i]["x"]);
    const Eigen::VectorXd expected = to_vector(cases[i]["u"]);
    const Eigen::VectorXd & u = core.compute(x, x_ref);
    ASSERT_EQ(u.size(), expected.size());
    for (Eigen::Index j = 0; j < u.size(); ++j) {
      EXPECT_NEAR(u(j), expected(j), kTolerance) << "case " << i << ", input " << j;
    }
  }
}

static void run_dynamic_trace(const std::string & equivalence_file)
{
  const auto ref = YAML::LoadFile(artifact_path(equivalence_file));
  const auto artifact = kcb::load_artifact(artifact_path(ref["artifact"].as<std::string>()));
  ASSERT_TRUE(artifact.has_dynamic_compensator);

  kcb::DynamicCompensatorCore core;
  core.configure(
    artifact.ctrl_A, artifact.ctrl_B, artifact.ctrl_C, artifact.ctrl_D, artifact.u_eq,
    ref["dt"].as<double>());
  core.reset();

  const auto ys = ref["y"];
  const auto us = ref["u"];
  ASSERT_EQ(ys.size(), us.size());
  ASSERT_GT(ys.size(), 0u);
  for (std::size_t k = 0; k < ys.size(); ++k) {
    const Eigen::VectorXd y = to_vector(ys[k]);
    const Eigen::VectorXd expected = to_vector(us[k]);
    const Eigen::VectorXd & u = core.step(y);
    ASSERT_EQ(u.size(), expected.size());
    for (Eigen::Index j = 0; j < u.size(); ++j) {
      // The trace is cumulative: an error at any step compounds, so failing
      // late means discretization drift, failing at k=0 means Dd/sign bugs.
      // The tolerance scales with |expected| because the compensator may be
      // open-loop unstable (normal for observer-based designs on an unstable
      // plant), so late-trace values grow large and only relative agreement
      // is meaningful there.
      const double tol = kTolerance * std::max(1.0, std::abs(expected(j)));
      ASSERT_NEAR(u(j), expected(j), tol)
        << equivalence_file << ": step " << k << ", input " << j;
    }
  }
}

TEST(NumericalEquivalence, LqgTraceMatchesPython) { run_dynamic_trace("equivalence_lqg.yaml"); }

TEST(NumericalEquivalence, HinfTraceMatchesPython) { run_dynamic_trace("equivalence_hinf.yaml"); }

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
