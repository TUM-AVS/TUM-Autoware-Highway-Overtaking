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

#ifndef TUM_HIGHWAY_OVERTAKING__DATA_STRUCTS_HPP_
#define TUM_HIGHWAY_OVERTAKING__DATA_STRUCTS_HPP_

#include <autoware/behavior_path_planner_common/utils/path_safety_checker/path_safety_checker_parameters.hpp>  // NOLINT
#include <autoware/route_handler/route_handler.hpp>
#include <autoware_utils/geometry/boost_geometry.hpp>
#include <autoware_vehicle_info_utils/vehicle_info.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_perception_msgs/msg/predicted_objects.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <lanelet2_core/primitives/Lanelet.h>
#include <lanelet2_core/primitives/Polygon.h>

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace tum::highway_overtaking
{
using autoware::behavior_path_planner::utils::path_safety_checker::ExtendedPredictedObject;
using autoware::behavior_path_planner::utils::path_safety_checker::ExtendedPredictedObjects;
using autoware::behavior_path_planner::utils::path_safety_checker::ObjectTypesToCheck;
using autoware::route_handler::RouteHandler;
using autoware::vehicle_info_utils::VehicleInfo;
using autoware_perception_msgs::msg::PredictedObjects;
using autoware_utils::Polygon2d;
using nav_msgs::msg::Odometry;

enum class DecisionLogic : std::uint8_t { MOBIL = 0, FSM = 1, HYBRID = 2 };

enum class Direction : std::uint8_t { NONE = 0, LEFT = 1, RIGHT = 2 };

inline const char * to_string(const Direction direction)
{
  switch (direction) {
    case Direction::LEFT:
      return "LEFT";
    case Direction::RIGHT:
      return "RIGHT";
    case Direction::NONE:
    default:
      return "NONE";
  }
}

inline const char * to_string(const DecisionLogic logic)
{
  switch (logic) {
    case DecisionLogic::MOBIL:
      return "mobil";
    case DecisionLogic::FSM:
      return "fsm";
    case DecisionLogic::HYBRID:
    default:
      return "hybrid";
  }
}

/// Lane sequences used to classify objects: the lanes ego drives on and the lanes ego would
/// change into.
struct Lanes
{
  lanelet::ConstLanelet ego_lane;
  lanelet::ConstLanelets current;
  lanelet::ConstLanelets target;
};

/// 2D polygons of the lane sequences in Lanes.
struct LanesPolygon
{
  lanelet::BasicPolygon2d current;
  lanelet::BasicPolygon2d target;
};

/// Output of the object filtering, sorted by distance to ego (closest first).
struct FilteredLanesObjects
{
  ExtendedPredictedObjects others;
  ExtendedPredictedObjects current_lane_leading;
  ExtendedPredictedObjects current_lane_trailing;
  ExtendedPredictedObjects target_lane_leading;
  ExtendedPredictedObjects target_lane_trailing;
};

struct ClosestLaneObject
{
  bool exists{false};
  ExtendedPredictedObject object;
};

/// Only the object nearest to ego per lane / side.
struct ClosestLanesObjects
{
  ClosestLaneObject others;
  ClosestLaneObject current_lane_leading;
  ClosestLaneObject current_lane_trailing;
  ClosestLaneObject target_lane_leading;
  ClosestLaneObject target_lane_trailing;
};

/// Intelligent Driver Model parameters.
struct IdmParameters
{
  double max_acceleration{1.5};                 // [m/s^2] a
  double comfortable_deceleration{2.0};         // [m/s^2] b
  double safety_time_gap{1.0};                  // [s]     T
  double minimum_distance{3.0};                 // [m]     s_0
  double acceleration_exponent{4.0};            // [-]     delta
  double desired_velocity_ego{27.78};           // [m/s]   v_0 ego
  double desired_velocity_fast_vehicles{22.2};  // [m/s]   v_0 cars, motorcycles, ...
  double desired_velocity_slow_vehicles{2.0};   // [m/s]   v_0 trucks, buses, trailers
};

/// MOBIL (Minimizing Overall Braking Induced by Lane changes) parameters.
struct MobilParameters
{
  double safe_braking{3.0};                    // [m/s^2] b_safe
  double acc_threshold{0.08};                  // [m/s^2] delta a_th
  double acc_bias{0.14};                       // [m/s^2] delta a_bias (keep-right bias)
  double politeness_factor{0.5};               // [-]     p
  double critical_velocity_congestion{16.77};  // [m/s]   v_crit
};

struct MobilDecisionParameters
{
  MobilParameters mobil_params{};
  int min_approval_cycles{7};  // MOBIL must agree this many cycles in a row
};

/// FSM states of the overtaking manoeuvre.
enum class OvertakingState : std::uint8_t {
  NormalDriving = 0,
  LeadVehicleDetectionAndApproaching,
  FollowingLeadVehicle,
  LeftLaneChange,
  Passing,
  RightLaneChange
};

inline const char * to_string(const OvertakingState state)
{
  switch (state) {
    case OvertakingState::NormalDriving:
      return "NormalDriving";
    case OvertakingState::LeadVehicleDetectionAndApproaching:
      return "LeadVehicleDetectionAndApproaching";
    case OvertakingState::FollowingLeadVehicle:
      return "FollowingLeadVehicle";
    case OvertakingState::LeftLaneChange:
      return "LeftLaneChange";
    case OvertakingState::Passing:
      return "Passing";
    case OvertakingState::RightLaneChange:
      return "RightLaneChange";
    default:
      return "Unknown";
  }
}

struct FsmRuntimeData
{
  OvertakingState state{OvertakingState::NormalDriving};
  rclcpp::Time state_enter_time{0, 0, RCL_ROS_TIME};
  bool initialized{false};
};

struct FsmDecisionParameters
{
  double approach_headway_threshold{10.0};      // [s]
  double approach_range_threshold{150.0};       // [m]
  double overtake_headway_threshold{4.0};       // [s]
  double safe_follower_headway_threshold{0.8};  // [s]
  double min_state_hold_time{0.2};              // [s]
  double min_hold_time_before_return{5.0};      // [s]
  double min_relative_speed_to_lead{0.5};       // [m/s]
};

struct HybridDecisionParameters
{
  double minimum_diff_to_speed_limit{2.09};  // [m/s] ego must be this much below the limit
};

/// The vehicle ego is currently overtaking (hybrid logic only).
struct OvertakenObjectInfo
{
  std::optional<std::string> object_id{std::nullopt};
  lanelet::ConstLanelets right_lane_sequence{};
};

/// Parameters loaded from highway_lane_change.param.yaml (see parameters.hpp).
struct Parameters
{
  DecisionLogic decision_logic{DecisionLogic::HYBRID};

  double minimum_speed_limit_for_highway{22.0};              // [m/s]
  double minimum_distance_to_next_regulatory_element{50.0};  // [m]
  double backward_path_search_length{300.0};                 // [m]
  double forward_path_search_length{300.0};                  // [m]

  double overtaken_object_lane_sequence_forward{500.0};   // [m]
  double overtaken_object_lane_sequence_backward{150.0};  // [m]
  double minimum_distance_to_trailing_vehicle{50.0};      // [m]
  double maximum_distance_to_leading_vehicle{80.0};       // [m] hybrid only

  // Remaining length of the target lane (within the route) that must be available before a
  // lane change is requested.
  double minimum_remaining_target_lane_length{1000.0};  // [m]
  double overtaking_risk_factor{1.2};                   // [-]

  double stopped_object_velocity_threshold{1.0};  // [m/s]

  double lane_change_timeout{15.0};     // [s]
  double passing_timeout{25.0};         // [s]
  double abort_cooldown_duration{3.0};  // [s]

  ObjectTypesToCheck target_object_types{};

  IdmParameters idm{};
  MobilDecisionParameters mobil{};
  FsmDecisionParameters fsm{};
  HybridDecisionParameters hybrid{};
};

/// Snapshot of all inputs the decider works on in one cycle (own type, independent of the
/// behavior_path_planner's PlannerData).
struct PlannerData
{
  std::shared_ptr<const RouteHandler> route_handler;
  Odometry::ConstSharedPtr self_odometry;
  PredictedObjects::ConstSharedPtr dynamic_object;
  VehicleInfo vehicle_info{};
  double max_vel{0.0};  // [m/s] stack-wide velocity limit (common.param.yaml max_vel)
};

/// Data derived from PlannerData for the current cycle.
struct EgoContext
{
  double ego_velocity{0.0};  // [m/s], clamped to >= 0.1
  lanelet::ConstLanelets current_lanelets;
  lanelet::ConstLanelet ego_lanelet;
  std::optional<lanelet::ConstLanelet> left_lanelet;
  std::optional<lanelet::ConstLanelet> right_lanelet;

  ClosestLaneObject current_lane_leading;
  ClosestLaneObject current_lane_trailing;
  ClosestLaneObject left_lane_leading;
  ClosestLaneObject left_lane_trailing;
  ClosestLaneObject right_lane_leading;
  ClosestLaneObject right_lane_trailing;
};

/// Decision state that persists across cycles.
struct DecisionState
{
  bool left_request_active{false};
  bool right_request_active{false};
  bool is_lane_change_finished{false};

  std::vector<lanelet::Id> left_target_lane_ids;
  std::vector<lanelet::Id> right_target_lane_ids;
  std::vector<lanelet::Id> original_lane_ids;
  std::vector<lanelet::Id> request_source_lane_ids;

  // number of completed lane changes to the left that have not been reverted yet
  int lane_change_counter{0};

  rclcpp::Time lane_change_start_time{0, 0, RCL_ROS_TIME};
  rclcpp::Time lane_change_finish_time{0, 0, RCL_ROS_TIME};

  FsmRuntimeData fsm;

  int mobil_approval_counter_left{0};
  int mobil_approval_counter_right{0};

  OvertakenObjectInfo overtaken_object;
  bool passing_timeout_triggered{false};
};

/// DIAGNOSTIC INSTRUMENTATION: values of one MOBIL evaluation (filled while evaluating, no
/// influence on the decision).
struct MobilTrace
{
  bool evaluated{false};
  bool no_current_leader{false};  // LEFT returns early without a current-lane leader
  double ego_acc_current{0.0};
  double ego_acc_pre{0.0};
  double ego_acc_post{0.0};
  bool follower_exists{false};
  double follower_acc_pre{0.0};
  double follower_acc_post{0.0};
  double acc_sum{0.0};
  double threshold{0.0};
  bool safety_ok{true};
  bool incentive_ok{false};
  bool decision{false};  // single-cycle MOBIL decision
  int counter{0};        // approval counter after this cycle
  bool stable{false};    // counter >= min_approval_cycles
};

/// DIAGNOSTIC INSTRUMENTATION: one evaluate() call.
struct DecisionTrace
{
  bool evaluated{false};
  std::string result{"NONE"};
  std::string early_exit;
  MobilTrace left;
  MobilTrace right;
  // hybrid
  double required_length{0.0};
  double remaining_left{0.0};
  double permitted_max_vel{0.0};
  double diff_to_permitted_vel{0.0};
  bool left_gate_speed{false};
  bool left_requested{false};
  bool can_return_right{false};
  std::string return_right_status;
  bool right_requested{false};
  bool overtake_next{false};
  double passing_elapsed{-1.0};
  bool passing_timeout_triggered{false};
};

}  // namespace tum::highway_overtaking

#endif  // TUM_HIGHWAY_OVERTAKING__DATA_STRUCTS_HPP_
