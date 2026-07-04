// Copyright (c) 2026 Rahgir Rafi
// Licensed under the MIT License.

#include "kontrolem_controllers_base/artifact.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <stdexcept>
#include <string>
#include <vector>

namespace kontrolem_controllers_base
{

namespace
{

[[noreturn]] void fail(const std::string & msg)
{
  throw std::runtime_error("artifact: " + msg);
}

YAML::Node require(const YAML::Node & root, const std::string & key)
{
  const auto node = root[key];
  if (!node) {
    fail("missing required field '" + key + "'");
  }
  return node;
}

std::vector<std::string> read_string_list(const YAML::Node & root, const std::string & key)
{
  const auto node = require(root, key);
  if (!node.IsSequence()) {
    fail("'" + key + "' must be a list");
  }
  return node.as<std::vector<std::string>>();
}

Eigen::VectorXd read_vector(const YAML::Node & root, const std::string & key)
{
  const auto node = require(root, key);
  if (!node.IsSequence()) {
    fail("'" + key + "' must be a list of numbers");
  }
  Eigen::VectorXd v(node.size());
  for (std::size_t i = 0; i < node.size(); ++i) {
    v(static_cast<Eigen::Index>(i)) = node[i].as<double>();
  }
  return v;
}

Eigen::MatrixXd read_matrix(const YAML::Node & root, const std::string & key)
{
  const auto node = require(root, key);
  if (!node.IsSequence() || node.size() == 0 || !node[0].IsSequence()) {
    fail("'" + key + "' must be a non-empty list of rows");
  }
  const std::size_t rows = node.size();
  const std::size_t cols = node[0].size();
  Eigen::MatrixXd m(rows, cols);
  for (std::size_t r = 0; r < rows; ++r) {
    if (!node[r].IsSequence() || node[r].size() != cols) {
      fail("'" + key + "' row " + std::to_string(r) + " has inconsistent length");
    }
    for (std::size_t c = 0; c < cols; ++c) {
      m(static_cast<Eigen::Index>(r), static_cast<Eigen::Index>(c)) = node[r][c].as<double>();
    }
  }
  return m;
}

void check_shape(
  const Eigen::MatrixXd & m, Eigen::Index rows, Eigen::Index cols, const std::string & key)
{
  if (m.rows() != rows || m.cols() != cols) {
    fail(
      "'" + key + "' must be " + std::to_string(rows) + "x" + std::to_string(cols) + ", got " +
      std::to_string(m.rows()) + "x" + std::to_string(m.cols()));
  }
}

Artifact parse(const YAML::Node & root)
{
  Artifact a;

  a.schema_version = require(root, "schema_version").as<int>();
  if (a.schema_version != 1) {
    fail("unsupported schema_version " + std::to_string(a.schema_version) + " (expected 1)");
  }
  a.controller_type = require(root, "controller_type").as<std::string>();
  a.name = root["name"] ? root["name"].as<std::string>() : a.controller_type;

  a.joint_names = read_string_list(root, "joint_names");
  a.actuated_joint_names = read_string_list(root, "actuated_joint_names");
  a.output_names = read_string_list(root, "output_names");
  a.q_eq = read_vector(root, "q_eq");
  a.u_eq = read_vector(root, "u_eq");

  if (a.joint_names.empty()) {
    fail("'joint_names' must not be empty");
  }
  if (a.q_eq.size() != a.n_joints()) {
    fail("'q_eq' length must match joint_names");
  }
  if (a.actuated_joint_names.empty()) {
    fail("'actuated_joint_names' must not be empty");
  }
  if (a.u_eq.size() != a.n_actuated()) {
    fail("'u_eq' length must match actuated_joint_names");
  }
  for (const auto & name : a.actuated_joint_names) {
    if (std::find(a.joint_names.begin(), a.joint_names.end(), name) == a.joint_names.end()) {
      fail("actuated joint '" + name + "' is not in joint_names");
    }
  }

  // output_names -> OutputSpec ("<joint>.q" | "<joint>.qd")
  for (const auto & out : a.output_names) {
    OutputSpec spec{};
    std::string joint;
    if (out.size() > 3 && out.compare(out.size() - 3, 3, ".qd") == 0) {
      spec.velocity = true;
      joint = out.substr(0, out.size() - 3);
    } else if (out.size() > 2 && out.compare(out.size() - 2, 2, ".q") == 0) {
      spec.velocity = false;
      joint = out.substr(0, out.size() - 2);
    } else {
      fail("output '" + out + "' is neither '<joint>.q' nor '<joint>.qd'");
    }
    const auto it = std::find(a.joint_names.begin(), a.joint_names.end(), joint);
    if (it == a.joint_names.end()) {
      fail("output '" + out + "' names unknown joint '" + joint + "'");
    }
    spec.joint_index = std::distance(a.joint_names.begin(), it);
    a.output_specs.push_back(spec);
  }

  const bool has_K = static_cast<bool>(root["K"]);
  const bool has_ctrl = static_cast<bool>(root["ctrl_A"]) || static_cast<bool>(root["ctrl_B"]) ||
                        static_cast<bool>(root["ctrl_C"]) || static_cast<bool>(root["ctrl_D"]);
  if (has_K == has_ctrl) {
    fail(has_K ? "both 'K' and 'ctrl_*' present; the contract allows exactly one"
               : "neither 'K' nor 'ctrl_A..ctrl_D' present");
  }

  if (has_K) {
    a.has_static_gain = true;
    a.K = read_matrix(root, "K");
    check_shape(a.K, a.n_actuated(), a.n_states(), "K");
  } else {
    a.has_dynamic_compensator = true;
    a.ctrl_A = read_matrix(root, "ctrl_A");
    a.ctrl_B = read_matrix(root, "ctrl_B");
    a.ctrl_C = read_matrix(root, "ctrl_C");
    a.ctrl_D = read_matrix(root, "ctrl_D");
    const Eigen::Index n_ctrl = a.ctrl_A.rows();
    check_shape(a.ctrl_A, n_ctrl, n_ctrl, "ctrl_A");
    check_shape(a.ctrl_B, n_ctrl, a.n_outputs(), "ctrl_B");
    check_shape(a.ctrl_C, a.n_actuated(), n_ctrl, "ctrl_C");
    check_shape(a.ctrl_D, a.n_actuated(), a.n_outputs(), "ctrl_D");
    if (a.n_outputs() == 0) {
      fail("dynamic compensator requires non-empty output_names");
    }
  }

  if (const auto region = root["validity_region"]) {
    if (!region.IsMap()) {
      fail("'validity_region' must be a mapping {joint: bound}");
    }
    for (const auto & entry : region) {
      const auto joint = entry.first.as<std::string>();
      if (std::find(a.joint_names.begin(), a.joint_names.end(), joint) == a.joint_names.end()) {
        fail("validity_region names unknown joint '" + joint + "'");
      }
      const double bound = entry.second.as<double>();
      if (bound <= 0.0) {
        fail("validity_region bound for '" + joint + "' must be > 0");
      }
      a.validity_region[joint] = bound;
    }
  }

  return a;
}

}  // namespace

Artifact load_artifact(const std::string & path)
{
  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const YAML::Exception & e) {
    fail("cannot load '" + path + "': " + e.what());
  }
  return parse(root);
}

Artifact load_artifact_from_string(const std::string & yaml)
{
  YAML::Node root;
  try {
    root = YAML::Load(yaml);
  } catch (const YAML::Exception & e) {
    fail(std::string("cannot parse YAML: ") + e.what());
  }
  return parse(root);
}

}  // namespace kontrolem_controllers_base
