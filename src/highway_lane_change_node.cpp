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

#include "tum_highway_overtaking/highway_lane_change_node.hpp"

#include "tum_highway_overtaking/utils.hpp"

#include <autoware_utils/ros/marker_helper.hpp>
#include <autoware_utils/ros/uuid_helper.hpp>
#include <autoware_utils/system/stop_watch.hpp>
#include <autoware_vehicle_info_utils/vehicle_info_utils.hpp>

#include <algorithm>
#include <chrono>
#include <exception>
#include <functional>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <utility>

namespace tum::highway_overtaking
{
using std::placeholders::_1;

namespace
{
constexpr double kRerouteAvailabilityMaxAge = 1.0;    // [s]
constexpr double kMissingRouteUpdateWarnDelay = 1.0;  // [s]
}  // namespace

HighwayLaneChangeNode::HighwayLaneChangeNode(const rclcpp::NodeOptions & options)
: Node("highway_lane_change", options)
{
  // --- parameters ---
  node_params_ = loadNodeParameters(*this);
  params_ = loadParameters(*this);
  vehicle_info_ = autoware::vehicle_info_utils::VehicleInfoUtils(*this).getVehicleInfo();
  // same key as common.param.yaml, so that file can simply be passed to this node as well
  max_vel_ = declare_parameter<double>("max_vel", 27.77);

  route_handler_ = std::make_shared<RouteHandler>();
  decider_ = std::make_unique<HighwayLaneChangeDecider>(
    params_, get_clock(), get_logger().get_child("decider"));

  const auto now = this->now();
  state_enter_time_ = now;
  cooldown_until_ = now;
  last_request_time_ = now;

  // --- subscriptions ---
  sub_map_ = create_subscription<LaneletMapBin>(
    "~/input/vector_map", rclcpp::QoS(1).transient_local(),
    std::bind(&HighwayLaneChangeNode::onMap, this, _1));
  sub_route_ = create_subscription<LaneletRoute>(
    "~/input/route", rclcpp::QoS(1).transient_local(),
    std::bind(&HighwayLaneChangeNode::onRoute, this, _1));
  sub_odometry_ = create_subscription<nav_msgs::msg::Odometry>(
    "~/input/odometry", rclcpp::QoS(1), std::bind(&HighwayLaneChangeNode::onOdometry, this, _1));
  sub_objects_ = create_subscription<PredictedObjects>(
    "~/input/objects", rclcpp::QoS(1), std::bind(&HighwayLaneChangeNode::onObjects, this, _1));
  sub_operation_mode_ = create_subscription<OperationModeState>(
    "~/input/operation_mode_state", rclcpp::QoS(1).transient_local(),
    std::bind(&HighwayLaneChangeNode::onOperationMode, this, _1));
  sub_reroute_availability_ = create_subscription<RerouteAvailability>(
    "~/input/reroute_availability", rclcpp::QoS(1),
    std::bind(&HighwayLaneChangeNode::onRerouteAvailability, this, _1));
  sub_shift_number_ = create_subscription<Int32Stamped>(
    "~/input/shift_number", rclcpp::QoS(1),
    std::bind(&HighwayLaneChangeNode::onShiftNumber, this, _1));

  // --- service client (manual_lane_change_handler) ---
  client_set_preferred_lane_ = create_client<SetPreferredLane>("~/client/set_preferred_lane");

  // --- publishers ---
  pub_debug_state_ = create_publisher<StringStamped>("~/debug/state", rclcpp::QoS(1));
  pub_decision_trace_ =  // DIAGNOSTIC INSTRUMENTATION
    create_publisher<StringStamped>("~/debug/decision_trace", rclcpp::QoS(100));
  pub_processing_time_ =
    create_publisher<Float64Stamped>("~/debug/processing_time_ms", rclcpp::QoS(1));
  pub_debug_markers_ = create_publisher<MarkerArray>("~/debug/markers", rclcpp::QoS(1));

  // --- timer ---
  const double period_s = 1.0 / std::max(node_params_.update_rate, 0.1);
  timer_ = rclcpp::create_timer(
    this, get_clock(), rclcpp::Duration::from_seconds(period_s),
    std::bind(&HighwayLaneChangeNode::onTimer, this));

  RCLCPP_INFO(
    get_logger(), "Highway lane change node started (decision logic: %s, %.1f Hz).",
    to_string(params_.decision_logic), node_params_.update_rate);
}

// ---------------------------------------------------------------------------------------------
// callbacks
// ---------------------------------------------------------------------------------------------

void HighwayLaneChangeNode::onMap(const LaneletMapBin::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  route_handler_->setMap(*msg);
  map_received_ = true;
  RCLCPP_INFO(get_logger(), "Lanelet map received.");
}

void HighwayLaneChangeNode::onRoute(const LaneletRoute::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);

  const bool is_new_route = !route_uuid_ || (*route_uuid_ != msg->uuid);
  route_handler_->setRoute(*msg);
  route_uuid_ = msg->uuid;
  route_updated_since_request_ = true;

  if (is_new_route) {
    // a new mission: the mission planner dropped its saved original route and the handler
    // reset its shift number, so we start from scratch as well
    RCLCPP_INFO(get_logger(), "New route (uuid changed) received - resetting decision state.");
    decider_->reset();
    ++request_generation_;  // ignore responses to requests made for the old route
    request_in_flight_ = false;
    revert_request_due_ = false;
    pending_result_.reset();
    active_direction_ = Direction::NONE;
    not_on_highway_cycles_ = 0;
    transitionTo(NodeState::IDLE, now());
  }
}

void HighwayLaneChangeNode::onOdometry(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  odometry_ = msg;
}

void HighwayLaneChangeNode::onObjects(const PredictedObjects::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  objects_ = msg;
}

void HighwayLaneChangeNode::onOperationMode(const OperationModeState::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  operation_mode_ = msg;
}

void HighwayLaneChangeNode::onRerouteAvailability(const RerouteAvailability::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  reroute_availability_ = msg;
}

void HighwayLaneChangeNode::onShiftNumber(const Int32Stamped::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  handler_shift_number_ = msg;
}

void HighwayLaneChangeNode::onTimer()
{
  autoware_utils::StopWatch<std::chrono::milliseconds> stop_watch;
  stop_watch.tic();

  std::lock_guard<std::mutex> lock(mutex_);
  const auto now = this->now();

  if (!inputsReady()) {
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Waiting for inputs (map: %d, route: %d, odometry: %d, objects: %d).",
      static_cast<int>(map_received_), static_cast<int>(route_uuid_.has_value()),
      static_cast<int>(odometry_ != nullptr), static_cast<int>(objects_ != nullptr));
    publishDebug(now, stop_watch.toc());
    return;
  }

  PlannerData data;
  data.route_handler = route_handler_;
  data.self_odometry = odometry_;
  data.dynamic_object = objects_;
  data.vehicle_info = vehicle_info_;
  data.max_vel = max_vel_;
  if (!decider_->update(data)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "No current route context; holding maneuver state.");
    publishDebug(now, stop_watch.toc());
    return;
  }

  runStateMachine(now);
  publishDebug(now, stop_watch.toc());
}

// ---------------------------------------------------------------------------------------------
// state machine
// ---------------------------------------------------------------------------------------------

const char * HighwayLaneChangeNode::toString(const NodeState state)
{
  switch (state) {
    case NodeState::IDLE:
      return "IDLE";
    case NodeState::REQUEST_PENDING:
      return "REQUEST_PENDING";
    case NodeState::EXECUTING:
      return "EXECUTING";
    case NodeState::ABORTING:
      return "ABORTING";
    case NodeState::RECOVERING:
      return "RECOVERING";
    case NodeState::COOLDOWN:
      return "COOLDOWN";
    default:
      return "UNKNOWN";
  }
}

void HighwayLaneChangeNode::transitionTo(const NodeState next, const rclcpp::Time & now)
{
  if (node_state_ != next) {
    RCLCPP_INFO(get_logger(), "%s -> %s", toString(node_state_), toString(next));
  }
  node_state_ = next;
  state_enter_time_ = now;
}

void HighwayLaneChangeNode::startCooldown(const double duration_s, const rclcpp::Time & now)
{
  cooldown_until_ = now + rclcpp::Duration::from_seconds(std::max(duration_s, 0.0));
  transitionTo(NodeState::COOLDOWN, now);
}

void HighwayLaneChangeNode::startAbort(const rclcpp::Time & now, const char * reason)
{
  RCLCPP_WARN(get_logger(), "Aborting manoeuvre: %s. Reverting route to original lanes.", reason);
  active_direction_ = Direction::NONE;
  ++request_generation_;  // discard responses to the request that is being cancelled
  request_in_flight_ = false;
  pending_result_.reset();
  revert_request_due_ = true;  // first revert request goes out in the next cycle
  transitionTo(NodeState::ABORTING, now);
}

void HighwayLaneChangeNode::runStateMachine(const rclcpp::Time & now)
{
  // manual take-over (or not yet engaged): never leave a shifted route behind
  if (node_params_.require_autonomous_mode && !isAutonomous()) {
    const bool route_is_shifted =
      node_state_ == NodeState::EXECUTING || node_state_ == NodeState::REQUEST_PENDING ||
      (node_state_ == NodeState::IDLE && decider_->state().lane_change_counter > 0);
    if (route_is_shifted) {
      startAbort(now, "Autoware is not driving autonomously");
    } else if (node_state_ == NodeState::IDLE) {
      return;  // nothing to decide while the driver is in control
    }
  }

  switch (node_state_) {
    case NodeState::IDLE:
      handleIdle(now);
      break;
    case NodeState::REQUEST_PENDING:
      handleRequestPending(now);
      break;
    case NodeState::EXECUTING:
      handleExecuting(now);
      break;
    case NodeState::ABORTING:
      handleAborting(now);
      break;
    case NodeState::RECOVERING:
      handleRecovering(now);
      break;
    case NodeState::COOLDOWN:
      handleCooldown(now);
      break;
    default:
      break;
  }
}

void HighwayLaneChangeNode::handleIdle(const rclcpp::Time & now)
{
  const auto & decision_state = decider_->state();

  // ego left the highway (exit, speed limit drop, ...) with a shifted route -> revert
  if (decision_state.lane_change_counter > 0) {
    if (!decider_->isEgoOnHighway()) {
      ++not_on_highway_cycles_;
      if (not_on_highway_cycles_ >= node_params_.highway_exit_reset_cycles) {
        not_on_highway_cycles_ = 0;
        startAbort(now, "ego is no longer on a highway");
        return;
      }
    } else {
      not_on_highway_cycles_ = 0;
    }
  } else {
    not_on_highway_cycles_ = 0;
  }

  // cross-check with the handler's own bookkeeping
  if (handler_shift_number_ && rclcpp::Time(handler_shift_number_->stamp) >= last_request_time_) {
    const int handler_shift = handler_shift_number_->data;
    if (handler_shift == 0 && decision_state.lane_change_counter > 0) {
      RCLCPP_WARN(
        get_logger(),
        "manual_lane_change_handler reports no lane shift, but %d lane change(s) are tracked. "
        "Waiting for a physical return before clearing decision state.",
        decision_state.lane_change_counter);
      startAbort(now, "handler preferred-lane shift reset while ego is still displaced");
      return;
    }
    if (handler_shift != 0 && decision_state.lane_change_counter == 0) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "manual_lane_change_handler reports a lane shift (%d) this node did not request. "
        "Not interfering.",
        handler_shift);
      return;
    }
  }

  const auto direction = decider_->evaluate();
  publishDecisionTrace(now, direction);  // DIAGNOSTIC INSTRUMENTATION
  if (direction == Direction::NONE) {
    return;
  }

  if (!isRerouteAvailable()) {
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Lane change %s requested, but rerouting is not available (another behavior module is "
      "running). Waiting.",
      to_string(direction));
    return;
  }

  const auto command = toServiceCommand(direction, decision_state.lane_change_counter);
  if (!sendRequest(command, now)) {
    startCooldown(node_params_.request_retry_interval, now);
    return;
  }

  decider_->onRequestSent(direction);
  active_direction_ = direction;
  RCLCPP_INFO(
    get_logger(), "Requested lane change %s (set_preferred_lane command %u).", to_string(direction),
    static_cast<unsigned>(command));
  transitionTo(NodeState::REQUEST_PENDING, now);
}

void HighwayLaneChangeNode::handleRequestPending(const rclcpp::Time & now)
{
  if (pending_result_) {
    const ServiceResult result = *pending_result_;
    pending_result_.reset();
    last_service_message_ = result.message;

    if (result.success) {
      RCLCPP_INFO(
        get_logger(), "Lane change %s accepted by manual_lane_change_handler: %s",
        to_string(active_direction_), result.message.c_str());
      decider_->onRequestAccepted(active_direction_);
      transitionTo(NodeState::EXECUTING, now);
    } else {
      RCLCPP_WARN(
        get_logger(), "Lane change %s rejected by manual_lane_change_handler: %s",
        to_string(active_direction_), result.message.c_str());
      active_direction_ = Direction::NONE;
      startCooldown(node_params_.rejected_request_cooldown, now);
    }
    return;
  }

  if ((now - last_request_time_).seconds() > node_params_.service_response_timeout) {
    RCLCPP_ERROR(
      get_logger(), "No response from set_preferred_lane within %.1f s.",
      node_params_.service_response_timeout);
    request_in_flight_ = false;
    ++request_generation_;  // a late response must not be processed
    // we cannot know whether the shift was applied -> revert to be safe
    startAbort(now, "service response timeout");
  }
}

void HighwayLaneChangeNode::handleExecuting(const rclcpp::Time & now)
{
  if (decider_->hasReachedTargetLane(active_direction_) && isRerouteAvailable()) {
    decider_->onLaneChangeCompleted(active_direction_);
    active_direction_ = Direction::NONE;
    transitionTo(NodeState::IDLE, now);
    return;
  }

  const double elapsed = (now - decider_->state().lane_change_start_time).seconds();
  if (elapsed > params_.lane_change_timeout) {
    // A running BPP module owns execution. Do not cancel a safe, already approved
    // maneuver because its waiting + execution time exceeds the request timeout.
    // Unknown/stale planner status also cannot justify changing its route.
    if (!isRerouteAvailable()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Lane-change timeout deferred: planner busy or reroute status unavailable.");
      return;
    }
    startAbort(now, "lane change timeout");
    return;
  }

  if (
    !route_updated_since_request_ &&
    (now - state_enter_time_).seconds() > kMissingRouteUpdateWarnDelay) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "No route update received since the request was accepted. The mission planner probably "
      "rejected the preferred lane change (see its log). Waiting for the timeout.");
  }
}

void HighwayLaneChangeNode::handleAborting(const rclcpp::Time & now)
{
  if (pending_result_) {
    const ServiceResult result = *pending_result_;
    pending_result_.reset();
    last_service_message_ = result.message;

    if (result.success) {
      RCLCPP_INFO(
        get_logger(), "Route-reset request accepted; waiting for physical recovery: %s",
        result.message.c_str());
      decider_->onAbort();
      transitionTo(NodeState::RECOVERING, now);
    } else {
      RCLCPP_WARN(
        get_logger(), "Reverting the route failed (%s). Retrying in %.1f s.",
        result.message.c_str(), node_params_.request_retry_interval);
    }
    return;
  }

  if (request_in_flight_) {
    if ((now - last_request_time_).seconds() > node_params_.service_response_timeout) {
      RCLCPP_ERROR(get_logger(), "No response to the revert request. Retrying.");
      request_in_flight_ = false;
      ++request_generation_;
    }
    return;
  }

  const bool retry_due =
    (now - last_request_time_).seconds() >= node_params_.request_retry_interval;
  if (revert_request_due_ || retry_due) {
    if (!isRerouteAvailable()) {
      return;  // do not reroute while another BPP module is executing
    }
    revert_request_due_ = false;
    if (!sendRequest(SetPreferredLane::Request::AUTO, now)) {
      last_request_time_ = now;  // service not available: try again after the interval
    }
  }
}

void HighwayLaneChangeNode::handleRecovering(const rclcpp::Time & now)
{
  // Handler shift=0 and a successful AUTO reply describe the route, not ego's lane.
  // The BPP must also release execution before another discretionary request is allowed.
  if (decider_->hasReachedOriginalLane() && isRerouteAvailable()) {
    decider_->onRecoveryCompleted();
    active_direction_ = Direction::NONE;
    startCooldown(params_.abort_cooldown_duration, now);
    return;
  }
  RCLCPP_WARN_THROTTLE(
    get_logger(), *get_clock(), 5000,
    "Recovery pending: ego has not completed its return to the original lane.");
  // The handler acknowledges before the mission planner. Retry only if no route update
  // confirmed the reset; do not repeatedly cancel a valid but temporarily blocked return.
  if (
    !route_updated_since_request_ && isRerouteAvailable() &&
    (now - state_enter_time_).seconds() > params_.lane_change_timeout) {
    startAbort(now, "route reset has not been confirmed by a route update");
  }
}

void HighwayLaneChangeNode::handleCooldown(const rclcpp::Time & now)
{
  if (now >= cooldown_until_) {
    transitionTo(NodeState::IDLE, now);
  }
}

// ---------------------------------------------------------------------------------------------
// helpers
// ---------------------------------------------------------------------------------------------

bool HighwayLaneChangeNode::inputsReady() const
{
  return map_received_ && route_uuid_.has_value() && odometry_ != nullptr && objects_ != nullptr;
}

bool HighwayLaneChangeNode::isAutonomous() const
{
  return operation_mode_ && operation_mode_->mode == OperationModeState::AUTONOMOUS &&
         operation_mode_->is_autoware_control_enabled;
}

bool HighwayLaneChangeNode::hasFreshRerouteStatus() const
{
  if (!reroute_availability_) {
    return false;
  }
  const double age = (now() - rclcpp::Time(reroute_availability_->stamp)).seconds();
  return age >= 0.0 && age <= kRerouteAvailabilityMaxAge;
}

bool HighwayLaneChangeNode::isRerouteAvailable() const
{
  return hasFreshRerouteStatus() && reroute_availability_->availability;
}

std::uint8_t HighwayLaneChangeNode::toServiceCommand(
  const Direction direction, const int lane_change_counter)
{
  if (direction == Direction::LEFT) {
    return SetPreferredLane::Request::LEFT;
  }
  // Returning to the right: if this is the last shift to undo, restore the original route
  // exactly (AUTO). Otherwise shift one lane right.
  if (lane_change_counter <= 1) {
    return SetPreferredLane::Request::AUTO;
  }
  return SetPreferredLane::Request::RIGHT;
}

bool HighwayLaneChangeNode::sendRequest(const std::uint8_t command, const rclcpp::Time & now)
{
  if (!client_set_preferred_lane_->service_is_ready()) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "set_preferred_lane service is not available. Is manual_lane_change_handler running?");
    return false;
  }

  auto request = std::make_shared<SetPreferredLane::Request>();
  request->lane_change_direction = command;

  const std::uint64_t generation = ++request_generation_;
  request_in_flight_ = true;
  pending_result_.reset();
  last_request_time_ = now;
  active_command_ = command;
  route_updated_since_request_ = false;

  const auto future_and_request_id = client_set_preferred_lane_->async_send_request(
    request, [this, generation](rclcpp::Client<SetPreferredLane>::SharedFuture future) {
      std::lock_guard<std::mutex> lock(mutex_);
      if (generation != request_generation_) {
        return;  // stale response (timeout, new route, ...)
      }
      ServiceResult result;
      result.generation = generation;
      try {
        const auto response = future.get();
        result.success = response->status.success;
        result.message = response->status.message;
      } catch (const std::exception & e) {
        result.success = false;
        result.message = std::string("exception: ") + e.what();
      }
      pending_result_ = result;
      request_in_flight_ = false;
    });
  (void)future_and_request_id;  // the response is handled in the callback above

  return true;
}

// ---------------------------------------------------------------------------------------------
// debug output
// ---------------------------------------------------------------------------------------------

void HighwayLaneChangeNode::publishDebug(const rclcpp::Time & now, const double processing_time_ms)
{
  {
    Float64Stamped msg;
    msg.stamp = now;
    msg.data = processing_time_ms;
    pub_processing_time_->publish(msg);
  }

  {
    StringStamped msg;
    msg.stamp = now;
    std::string text = std::string("state=") + toString(node_state_);
    if (active_direction_ != Direction::NONE) {
      text += std::string(" active=") + to_string(active_direction_) +
              " cmd=" + std::to_string(static_cast<unsigned>(active_command_));
    }
    text += std::string(" autonomous=") + (isAutonomous() ? "y" : "n");
    text += std::string(" reroute_available=") + (isRerouteAvailable() ? "y" : "n");
    text += std::string(" reroute_status_fresh=") + (hasFreshRerouteStatus() ? "y" : "n");
    text +=
      std::string(" original_lane_reached=") + (decider_->hasReachedOriginalLane() ? "y" : "n");
    if (handler_shift_number_) {
      text += " handler_shift=" + std::to_string(handler_shift_number_->data);
    }
    text += " | " + decider_->debugString();
    if (!last_service_message_.empty()) {
      text += " | last_service_msg=\"" + last_service_message_ + "\"";
    }
    msg.data = text;
    pub_debug_state_->publish(msg);
  }

  if (node_params_.publish_debug_markers && pub_debug_markers_->get_subscription_count() > 0) {
    pub_debug_markers_->publish(createMarkers(now));
  }
}

// DIAGNOSTIC INSTRUMENTATION: one JSON record per policy evaluation (IDLE cycles only).
namespace
{
std::string jsonObject(const ClosestLaneObject & obj)
{
  if (!obj.exists) {
    return "null";
  }
  std::ostringstream ss;
  ss << std::fixed << std::setprecision(3) << "{\"id\":\""
     << autoware_utils::to_hex_string(obj.object.uuid).substr(0, 8)
     << "\",\"dist\":" << obj.object.dist_from_ego
     << ",\"v\":" << utils::getObjectVelocity(obj.object) << "}";
  return ss.str();
}

std::string jsonMobil(const MobilTrace & m)
{
  std::ostringstream ss;
  ss << std::boolalpha << std::fixed << std::setprecision(4) << "{\"evaluated\":" << m.evaluated
     << ",\"no_current_leader\":" << m.no_current_leader
     << ",\"ego_acc_current\":" << m.ego_acc_current << ",\"ego_acc_pre\":" << m.ego_acc_pre
     << ",\"ego_acc_post\":" << m.ego_acc_post << ",\"follower_exists\":" << m.follower_exists
     << ",\"follower_acc_pre\":" << m.follower_acc_pre
     << ",\"follower_acc_post\":" << m.follower_acc_post << ",\"acc_sum\":" << m.acc_sum
     << ",\"threshold\":" << m.threshold << ",\"safety_ok\":" << m.safety_ok
     << ",\"incentive_ok\":" << m.incentive_ok << ",\"decision\":" << m.decision
     << ",\"counter\":" << m.counter << ",\"stable\":" << m.stable << "}";
  return ss.str();
}
}  // namespace

void HighwayLaneChangeNode::publishDecisionTrace(
  const rclcpp::Time & now, const Direction direction)
{
  const auto & t = decider_->trace();
  const auto & st = decider_->state();
  const auto & ctx = decider_->context();
  std::ostringstream ss;
  ss << std::boolalpha << std::fixed << std::setprecision(4) << "{\"stamp\":" << now.seconds()
     << ",\"logic\":\"" << to_string(decider_->parameters().decision_logic) << "\""
     << ",\"node_state\":\"" << toString(node_state_) << "\""
     << ",\"result\":\"" << to_string(direction) << "\""
     << ",\"early_exit\":\"" << t.early_exit << "\""
     << ",\"info\":\"" << decider_->lastDecisionInfo() << "\""
     << ",\"reroute_available\":" << isRerouteAvailable()
     << ",\"lane_change_counter\":" << st.lane_change_counter
     << ",\"is_lane_change_finished\":" << st.is_lane_change_finished
     << ",\"mobil_cnt_left\":" << st.mobil_approval_counter_left
     << ",\"mobil_cnt_right\":" << st.mobil_approval_counter_right << ",\"fsm_state\":\""
     << to_string(st.fsm.state) << "\""
     << ",\"tracked_id\":\""
     << (st.overtaken_object.object_id ? st.overtaken_object.object_id->substr(0, 8) : "") << "\""
     << ",\"ego_v\":" << ctx.ego_velocity << ",\"ego_lanelet\":" << ctx.ego_lanelet.id()
     << ",\"left_lanelet\":" << (ctx.left_lanelet ? "true" : "false")
     << ",\"right_lanelet\":" << (ctx.right_lanelet ? "true" : "false")
     << ",\"cur_lead\":" << jsonObject(ctx.current_lane_leading)
     << ",\"cur_trail\":" << jsonObject(ctx.current_lane_trailing)
     << ",\"left_lead\":" << jsonObject(ctx.left_lane_leading)
     << ",\"left_trail\":" << jsonObject(ctx.left_lane_trailing)
     << ",\"right_lead\":" << jsonObject(ctx.right_lane_leading)
     << ",\"right_trail\":" << jsonObject(ctx.right_lane_trailing)
     << ",\"mobil_left\":" << jsonMobil(t.left) << ",\"mobil_right\":" << jsonMobil(t.right)
     << ",\"hybrid\":{\"required_length\":" << t.required_length
     << ",\"remaining_left\":" << t.remaining_left
     << ",\"permitted_max_vel\":" << t.permitted_max_vel
     << ",\"diff_to_permitted_vel\":" << t.diff_to_permitted_vel
     << ",\"left_gate_speed\":" << t.left_gate_speed << ",\"left_requested\":" << t.left_requested
     << ",\"can_return_right\":" << t.can_return_right << ",\"return_right_status\":\""
     << t.return_right_status << "\""
     << ",\"right_requested\":" << t.right_requested << ",\"overtake_next\":" << t.overtake_next
     << ",\"passing_elapsed\":" << t.passing_elapsed
     << ",\"passing_timeout_triggered\":" << t.passing_timeout_triggered << "}}";
  StringStamped msg;
  msg.stamp = now;
  msg.data = ss.str();
  pub_decision_trace_->publish(msg);
}

MarkerArray HighwayLaneChangeNode::createMarkers(const rclcpp::Time & now) const
{
  using autoware_utils::create_default_marker;
  using autoware_utils::create_marker_color;
  using autoware_utils::create_marker_scale;
  using visualization_msgs::msg::Marker;

  MarkerArray markers;
  if (!odometry_) {
    return markers;
  }

  const auto lifetime = rclcpp::Duration::from_seconds(0.3);
  int id = 0;

  // state text above ego
  {
    auto marker = create_default_marker(
      "map", now, "highway_lane_change/state", id++, Marker::TEXT_VIEW_FACING,
      create_marker_scale(0.0, 0.0, 1.0), create_marker_color(1.0F, 1.0F, 1.0F, 0.9F));
    marker.pose = odometry_->pose.pose;
    marker.pose.position.z += 3.0;
    marker.lifetime = lifetime;
    const auto & st = decider_->state();
    marker.text = std::string("HLC ") + toString(node_state_) +
                  " | counter=" + std::to_string(st.lane_change_counter) +
                  " | fsm=" + to_string(st.fsm.state);
    markers.markers.push_back(marker);
  }

  // closest objects per role
  const auto & ctx = decider_->context();
  const auto add_object = [&](
                            const ClosestLaneObject & obj, const char * label, const float r,
                            const float g, const float b) {
    if (!obj.exists) {
      return;
    }
    auto sphere = create_default_marker(
      "map", now, std::string("highway_lane_change/") + label, id++, Marker::SPHERE,
      create_marker_scale(1.5, 1.5, 1.5), create_marker_color(r, g, b, 0.6F));
    sphere.pose = obj.object.initial_pose;
    sphere.pose.position.z += 1.5;
    sphere.lifetime = lifetime;
    markers.markers.push_back(sphere);

    auto text = create_default_marker(
      "map", now, std::string("highway_lane_change/") + label + "_text", id++,
      Marker::TEXT_VIEW_FACING, create_marker_scale(0.0, 0.0, 0.8),
      create_marker_color(1.0F, 1.0F, 1.0F, 0.9F));
    text.pose = obj.object.initial_pose;
    text.pose.position.z += 3.0;
    text.lifetime = lifetime;
    text.text = label;
    markers.markers.push_back(text);
  };

  add_object(ctx.current_lane_leading, "current_leading", 1.0F, 0.5F, 0.0F);
  add_object(ctx.current_lane_trailing, "current_trailing", 1.0F, 0.8F, 0.0F);
  add_object(ctx.left_lane_leading, "left_leading", 0.0F, 0.6F, 1.0F);
  add_object(ctx.left_lane_trailing, "left_trailing", 0.0F, 0.3F, 1.0F);
  add_object(ctx.right_lane_leading, "right_leading", 0.0F, 1.0F, 0.4F);
  add_object(ctx.right_lane_trailing, "right_trailing", 0.0F, 0.7F, 0.3F);

  return markers;
}

}  // namespace tum::highway_overtaking

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(tum::highway_overtaking::HighwayLaneChangeNode)
