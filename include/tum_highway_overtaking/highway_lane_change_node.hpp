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

#ifndef TUM_HIGHWAY_OVERTAKING__HIGHWAY_LANE_CHANGE_NODE_HPP_
#define TUM_HIGHWAY_OVERTAKING__HIGHWAY_LANE_CHANGE_NODE_HPP_

#include "tum_highway_overtaking/data_structs.hpp"
#include "tum_highway_overtaking/decider.hpp"
#include "tum_highway_overtaking/parameters.hpp"

#include <autoware/route_handler/route_handler.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>
#include <autoware_internal_debug_msgs/msg/float64_stamped.hpp>
#include <autoware_internal_debug_msgs/msg/int32_stamped.hpp>
#include <autoware_internal_debug_msgs/msg/string_stamped.hpp>
#include <autoware_map_msgs/msg/lanelet_map_bin.hpp>
#include <autoware_perception_msgs/msg/predicted_objects.hpp>
#include <autoware_planning_msgs/msg/lanelet_route.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tier4_external_api_msgs/srv/set_preferred_lane.hpp>
#include <tier4_planning_msgs/msg/reroute_availability.hpp>
#include <unique_identifier_msgs/msg/uuid.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

namespace tum::highway_overtaking
{
using autoware_adapi_v1_msgs::msg::OperationModeState;
using autoware_internal_debug_msgs::msg::Float64Stamped;
using autoware_internal_debug_msgs::msg::Int32Stamped;
using autoware_internal_debug_msgs::msg::StringStamped;
using autoware_map_msgs::msg::LaneletMapBin;
using autoware_planning_msgs::msg::LaneletRoute;
using tier4_external_api_msgs::srv::SetPreferredLane;
using tier4_planning_msgs::msg::RerouteAvailability;
using visualization_msgs::msg::MarkerArray;

/**
 * @brief ROS node around HighwayLaneChangeDecider.
 *
 * Every cycle the node snapshots its inputs, lets the decider evaluate them and drives a small
 * state machine around the `set_preferred_lane` service of Autoware's
 * manual_lane_change_handler:
 *
 *   IDLE ──decision──▶ REQUEST_PENDING ──accepted──▶ EXECUTING ──ego on target lane──▶ IDLE
 *     ▲                     │ rejected                  │ timeout
 *     │                     ▼                           ▼
 *   COOLDOWN <- RECOVERING (physical return) <- ABORTING (request AUTO)
 *
 * The preferred-lane shift makes the upstream lane_change_left / lane_change_right modules
 * plan and execute the manoeuvre with their own safety checks. This node never publishes a
 * path or a route.
 */
class HighwayLaneChangeNode : public rclcpp::Node
{
public:
  explicit HighwayLaneChangeNode(const rclcpp::NodeOptions & options);

private:
  enum class NodeState : std::uint8_t {
    IDLE,
    REQUEST_PENDING,
    EXECUTING,
    ABORTING,
    RECOVERING,
    COOLDOWN
  };
  static const char * toString(const NodeState state);

  /// Result of the last set_preferred_lane call, filled by the response callback.
  struct ServiceResult
  {
    std::uint64_t generation{0};
    bool success{false};
    std::string message;
  };

  // --- callbacks ---
  void onMap(const LaneletMapBin::ConstSharedPtr msg);
  void onRoute(const LaneletRoute::ConstSharedPtr msg);
  void onOdometry(const nav_msgs::msg::Odometry::ConstSharedPtr msg);
  void onObjects(const PredictedObjects::ConstSharedPtr msg);
  void onOperationMode(const OperationModeState::ConstSharedPtr msg);
  void onRerouteAvailability(const RerouteAvailability::ConstSharedPtr msg);
  void onShiftNumber(const Int32Stamped::ConstSharedPtr msg);
  void onTimer();

  // --- state machine ---
  void runStateMachine(const rclcpp::Time & now);
  void handleIdle(const rclcpp::Time & now);
  void handleRequestPending(const rclcpp::Time & now);
  void handleExecuting(const rclcpp::Time & now);
  void handleAborting(const rclcpp::Time & now);
  void handleRecovering(const rclcpp::Time & now);
  void handleCooldown(const rclcpp::Time & now);
  void transitionTo(const NodeState next, const rclcpp::Time & now);
  void startCooldown(const double duration_s, const rclcpp::Time & now);
  void startAbort(const rclcpp::Time & now, const char * reason);

  // --- helpers ---
  bool inputsReady() const;
  bool isAutonomous() const;
  bool isRerouteAvailable() const;
  bool hasFreshRerouteStatus() const;
  bool sendRequest(const std::uint8_t command, const rclcpp::Time & now);
  static std::uint8_t toServiceCommand(const Direction direction, const int lane_change_counter);
  void publishDebug(const rclcpp::Time & now, const double processing_time_ms);
  void publishDecisionTrace(const rclcpp::Time & now, const Direction direction);  // DIAGNOSTIC
  MarkerArray createMarkers(const rclcpp::Time & now) const;

  // --- parameters ---
  NodeParameters node_params_;
  Parameters params_;
  VehicleInfo vehicle_info_;
  double max_vel_{0.0};

  // --- ROS I/O ---
  rclcpp::Subscription<LaneletMapBin>::SharedPtr sub_map_;
  rclcpp::Subscription<LaneletRoute>::SharedPtr sub_route_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odometry_;
  rclcpp::Subscription<PredictedObjects>::SharedPtr sub_objects_;
  rclcpp::Subscription<OperationModeState>::SharedPtr sub_operation_mode_;
  rclcpp::Subscription<RerouteAvailability>::SharedPtr sub_reroute_availability_;
  rclcpp::Subscription<Int32Stamped>::SharedPtr sub_shift_number_;
  rclcpp::Client<SetPreferredLane>::SharedPtr client_set_preferred_lane_;
  rclcpp::Publisher<StringStamped>::SharedPtr pub_debug_state_;
  rclcpp::Publisher<StringStamped>::SharedPtr pub_decision_trace_;  // DIAGNOSTIC INSTRUMENTATION
  rclcpp::Publisher<Float64Stamped>::SharedPtr pub_processing_time_;
  rclcpp::Publisher<MarkerArray>::SharedPtr pub_debug_markers_;
  rclcpp::TimerBase::SharedPtr timer_;

  // --- data (guarded by mutex_) ---
  std::mutex mutex_;
  std::shared_ptr<RouteHandler> route_handler_;
  bool map_received_{false};
  std::optional<unique_identifier_msgs::msg::UUID> route_uuid_;
  bool route_updated_since_request_{false};
  nav_msgs::msg::Odometry::ConstSharedPtr odometry_;
  PredictedObjects::ConstSharedPtr objects_;
  OperationModeState::ConstSharedPtr operation_mode_;
  RerouteAvailability::ConstSharedPtr reroute_availability_;
  Int32Stamped::ConstSharedPtr handler_shift_number_;

  // --- decision + state machine ---
  std::unique_ptr<HighwayLaneChangeDecider> decider_;
  NodeState node_state_{NodeState::IDLE};
  rclcpp::Time state_enter_time_;
  rclcpp::Time cooldown_until_;
  rclcpp::Time last_request_time_;
  Direction active_direction_{Direction::NONE};
  std::uint8_t active_command_{0};
  std::uint64_t request_generation_{0};
  std::optional<ServiceResult> pending_result_;
  bool request_in_flight_{false};
  bool revert_request_due_{false};
  int not_on_highway_cycles_{0};
  std::string last_service_message_;

  friend class HighwayLaneChangeNodeTest;
};

}  // namespace tum::highway_overtaking

#endif  // TUM_HIGHWAY_OVERTAKING__HIGHWAY_LANE_CHANGE_NODE_HPP_
