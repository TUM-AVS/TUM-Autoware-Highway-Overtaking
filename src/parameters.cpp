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

#include "tum_highway_overtaking/parameters.hpp"

#include <autoware_utils/ros/parameter.hpp>

#include <string>

namespace tum::highway_overtaking
{

DecisionLogic parseDecisionLogic(const std::string & name, bool & ok)
{
  ok = true;
  if (name == "mobil") {
    return DecisionLogic::MOBIL;
  }
  if (name == "fsm") {
    return DecisionLogic::FSM;
  }
  if (name == "hybrid") {
    return DecisionLogic::HYBRID;
  }
  ok = false;
  return DecisionLogic::MOBIL;
}

Parameters loadParameters(rclcpp::Node & node)
{
  using autoware_utils::get_or_declare_parameter;

  const std::string ns = "highway_lane_change.";
  Parameters p{};

  {
    const auto logic_name = get_or_declare_parameter<std::string>(node, ns + "decision_logic");
    bool ok = false;
    p.decision_logic = parseDecisionLogic(logic_name, ok);
    if (!ok) {
      RCLCPP_WARN(
        node.get_logger(), "Unknown decision_logic '%s'. Falling back to 'mobil'.",
        logic_name.c_str());
    }
  }

  p.minimum_speed_limit_for_highway =
    get_or_declare_parameter<double>(node, ns + "minimum_speed_limit_for_highway");
  p.minimum_distance_to_next_regulatory_element =
    get_or_declare_parameter<double>(node, ns + "minimum_distance_to_next_regulatory_element");
  p.backward_path_search_length =
    get_or_declare_parameter<double>(node, ns + "backward_path_search_length");
  p.forward_path_search_length =
    get_or_declare_parameter<double>(node, ns + "forward_path_search_length");

  p.overtaken_object_lane_sequence_forward =
    get_or_declare_parameter<double>(node, ns + "overtaken_object_lane_sequence_forward");
  p.overtaken_object_lane_sequence_backward =
    get_or_declare_parameter<double>(node, ns + "overtaken_object_lane_sequence_backward");
  p.minimum_distance_to_trailing_vehicle =
    get_or_declare_parameter<double>(node, ns + "minimum_distance_to_trailing_vehicle");
  p.maximum_distance_to_leading_vehicle =
    get_or_declare_parameter<double>(node, ns + "maximum_distance_to_leading_vehicle");

  p.minimum_remaining_target_lane_length =
    get_or_declare_parameter<double>(node, ns + "minimum_remaining_target_lane_length");
  p.overtaking_risk_factor = get_or_declare_parameter<double>(node, ns + "overtaking_risk_factor");

  p.stopped_object_velocity_threshold =
    get_or_declare_parameter<double>(node, ns + "stopped_object_velocity_threshold");

  p.lane_change_timeout = get_or_declare_parameter<double>(node, ns + "lane_change_timeout");
  p.passing_timeout = get_or_declare_parameter<double>(node, ns + "passing_timeout");
  p.abort_cooldown_duration =
    get_or_declare_parameter<double>(node, ns + "abort_cooldown_duration");

  {
    const std::string obj_ns = ns + "target_object.";
    auto & t = p.target_object_types;
    t.check_car = get_or_declare_parameter<bool>(node, obj_ns + "car");
    t.check_truck = get_or_declare_parameter<bool>(node, obj_ns + "truck");
    t.check_bus = get_or_declare_parameter<bool>(node, obj_ns + "bus");
    t.check_trailer = get_or_declare_parameter<bool>(node, obj_ns + "trailer");
    t.check_unknown = get_or_declare_parameter<bool>(node, obj_ns + "unknown");
    t.check_bicycle = get_or_declare_parameter<bool>(node, obj_ns + "bicycle");
    t.check_motorcycle = get_or_declare_parameter<bool>(node, obj_ns + "motorcycle");
    t.check_pedestrian = get_or_declare_parameter<bool>(node, obj_ns + "pedestrian");
  }

  {
    const std::string idm_ns = ns + "idm_parameters.";
    auto & idm = p.idm;
    idm.max_acceleration = get_or_declare_parameter<double>(node, idm_ns + "max_acceleration");
    idm.comfortable_deceleration =
      get_or_declare_parameter<double>(node, idm_ns + "comfortable_deceleration");
    idm.safety_time_gap = get_or_declare_parameter<double>(node, idm_ns + "safety_time_gap");
    idm.minimum_distance = get_or_declare_parameter<double>(node, idm_ns + "minimum_distance");
    idm.acceleration_exponent =
      get_or_declare_parameter<double>(node, idm_ns + "acceleration_exponent");
    idm.desired_velocity_ego =
      get_or_declare_parameter<double>(node, idm_ns + "desired_velocity_ego");
    idm.desired_velocity_fast_vehicles =
      get_or_declare_parameter<double>(node, idm_ns + "desired_velocity_fast_vehicles");
    idm.desired_velocity_slow_vehicles =
      get_or_declare_parameter<double>(node, idm_ns + "desired_velocity_slow_vehicles");
  }

  {
    const std::string mobil_ns = ns + "mobil_parameters.";
    auto & m = p.mobil.mobil_params;
    m.safe_braking = get_or_declare_parameter<double>(node, mobil_ns + "safe_braking");
    m.acc_threshold = get_or_declare_parameter<double>(node, mobil_ns + "acc_threshold");
    m.acc_bias = get_or_declare_parameter<double>(node, mobil_ns + "acc_bias");
    m.politeness_factor = get_or_declare_parameter<double>(node, mobil_ns + "politeness_factor");
    m.critical_velocity_congestion =
      get_or_declare_parameter<double>(node, mobil_ns + "critical_velocity_congestion");
    p.mobil.min_approval_cycles =
      get_or_declare_parameter<int>(node, mobil_ns + "min_approval_cycles");
  }

  {
    const std::string fsm_ns = ns + "fsm_parameters.";
    auto & f = p.fsm;
    f.approach_headway_threshold =
      get_or_declare_parameter<double>(node, fsm_ns + "approach_headway_threshold");
    f.approach_range_threshold =
      get_or_declare_parameter<double>(node, fsm_ns + "approach_range_threshold");
    f.overtake_headway_threshold =
      get_or_declare_parameter<double>(node, fsm_ns + "overtake_headway_threshold");
    f.safe_follower_headway_threshold =
      get_or_declare_parameter<double>(node, fsm_ns + "safe_follower_headway_threshold");
    f.min_state_hold_time = get_or_declare_parameter<double>(node, fsm_ns + "min_state_hold_time");
    f.min_hold_time_before_return =
      get_or_declare_parameter<double>(node, fsm_ns + "min_hold_time_before_return");
    f.min_relative_speed_to_lead =
      get_or_declare_parameter<double>(node, fsm_ns + "min_relative_speed_to_lead");
  }

  {
    const std::string hybrid_ns = ns + "hybrid_parameters.";
    p.hybrid.minimum_diff_to_speed_limit =
      get_or_declare_parameter<double>(node, hybrid_ns + "minimum_diff_to_speed_limit");
  }

  return p;
}

NodeParameters loadNodeParameters(rclcpp::Node & node)
{
  using autoware_utils::get_or_declare_parameter;

  NodeParameters p{};
  p.update_rate = get_or_declare_parameter<double>(node, "update_rate");
  p.require_autonomous_mode = get_or_declare_parameter<bool>(node, "require_autonomous_mode");
  p.service_response_timeout = get_or_declare_parameter<double>(node, "service_response_timeout");
  p.request_retry_interval = get_or_declare_parameter<double>(node, "request_retry_interval");
  p.rejected_request_cooldown = get_or_declare_parameter<double>(node, "rejected_request_cooldown");
  p.highway_exit_reset_cycles = get_or_declare_parameter<int>(node, "highway_exit_reset_cycles");
  p.publish_debug_markers = get_or_declare_parameter<bool>(node, "publish_debug_markers");
  return p;
}

}  // namespace tum::highway_overtaking
