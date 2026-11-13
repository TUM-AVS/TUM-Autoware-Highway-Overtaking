// Copyright 2026 Technical University of Munich
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef TUM_HIGHWAY_OVERTAKING__PARAMETERS_HPP_
#define TUM_HIGHWAY_OVERTAKING__PARAMETERS_HPP_

#include "tum_highway_overtaking/data_structs.hpp"

#include <rclcpp/rclcpp.hpp>

#include <string>

namespace tum::highway_overtaking
{

/// Parameters of the node itself (not of the decision logic).
struct NodeParameters
{
  double update_rate{10.0};               // [Hz]
  bool require_autonomous_mode{true};     // only act while Autoware drives autonomously
  double service_response_timeout{2.0};   // [s] max wait for set_preferred_lane response
  double request_retry_interval{1.0};     // [s] retry interval while reverting the route
  double rejected_request_cooldown{2.0};  // [s] pause after the handler rejected a request
  int highway_exit_reset_cycles{10};      // consecutive "not on highway" cycles before revert
  bool publish_debug_markers{true};
};

/// Reads the decision logic parameters from the `highway_lane_change.` namespace.
/// Every double must be written with a decimal point in the YAML file, otherwise
/// rclcpp throws at start-up (type mismatch).
Parameters loadParameters(rclcpp::Node & node);

/// Reads the node parameters (top-level namespace).
NodeParameters loadNodeParameters(rclcpp::Node & node);

/// Converts the `decision_logic` string ("mobil" | "fsm" | "hybrid") to the enum.
/// Unknown strings fall back to MOBIL and are reported through `ok`.
DecisionLogic parseDecisionLogic(const std::string & name, bool & ok);

}  // namespace tum::highway_overtaking

#endif  // TUM_HIGHWAY_OVERTAKING__PARAMETERS_HPP_
