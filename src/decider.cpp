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

#include "tum_highway_overtaking/decider.hpp"

#include "tum_highway_overtaking/utils.hpp"

#include <autoware/behavior_path_planner_common/utils/path_safety_checker/objects_filtering.hpp>
#include <autoware/behavior_path_planner_common/utils/path_safety_checker/safety_check.hpp>
#include <autoware/behavior_path_planner_common/utils/traffic_light_utils.hpp>
#include <autoware/behavior_path_planner_common/utils/utils.hpp>
#include <autoware/lanelet2_utils/geometry.hpp>
#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware_utils/ros/uuid_helper.hpp>

#include <autoware_perception_msgs/msg/predicted_object.hpp>

#include <boost/geometry/algorithms/disjoint.hpp>

#include <lanelet2_core/geometry/Polygon.h>
#include <lanelet2_routing/RoutingGraphContainer.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <iomanip>
#include <limits>
#include <optional>
#include <sstream>
#include <string>
#include <utility>

namespace tum::highway_overtaking
{
namespace bpp_utils = autoware::behavior_path_planner::utils;
namespace psc = autoware::behavior_path_planner::utils::path_safety_checker;
using autoware_perception_msgs::msg::PredictedObject;

namespace
{
constexpr double kInf = std::numeric_limits<double>::infinity();

std::string toDebug(const char * name, const ClosestLaneObject & obj)
{
  std::ostringstream ss;
  ss << name << ":";
  if (!obj.exists) {
    ss << "-";
  } else {
    ss << std::fixed << std::setprecision(1) << obj.object.dist_from_ego << "m/"
       << utils::getObjectVelocity(obj.object) * 3.6 << "kmh";
  }
  return ss.str();
}
}  // namespace

HighwayLaneChangeDecider::HighwayLaneChangeDecider(
  const Parameters & parameters, rclcpp::Clock::SharedPtr clock, const rclcpp::Logger & logger)
: params_(parameters), clock_(std::move(clock)), logger_(logger)
{
}

// ---------------------------------------------------------------------------------------------
// data preparation
// ---------------------------------------------------------------------------------------------

bool HighwayLaneChangeDecider::update(const PlannerData & data)
{
  data_ = data;
  ctx_ = EgoContext();
  context_valid_ = false;

  if (!data_.route_handler || !data_.self_odometry || !data_.dynamic_object) {
    return false;
  }
  if (!data_.route_handler->isHandlerReady()) {
    return false;
  }

  const auto & ego_pose = data_.self_odometry->pose.pose;
  const auto & twist = data_.self_odometry->twist.twist;
  ctx_.ego_velocity = std::max(std::hypot(twist.linear.x, twist.linear.y), 0.1);

  lanelet::ConstLanelet ego_lanelet;
  if (!data_.route_handler->getClosestLaneletWithinRoute(ego_pose, &ego_lanelet)) {
    RCLCPP_DEBUG_THROTTLE(logger_, *clock_, 5000, "Ego is not on a route lanelet.");
    return false;
  }
  ctx_.ego_lanelet = ego_lanelet;

  ctx_.current_lanelets = data_.route_handler->getLaneletSequence(
    ego_lanelet, ego_pose, params_.backward_path_search_length, params_.forward_path_search_length);
  if (ctx_.current_lanelets.empty()) {
    return false;
  }

  ctx_.left_lanelet = data_.route_handler->getLeftLanelet(ego_lanelet, false, false);
  ctx_.right_lanelet = data_.route_handler->getRightLanelet(ego_lanelet, false, false);

  context_valid_ = true;
  return true;
}

lanelet::ConstLanelets HighwayLaneChangeDecider::getAdjacentLanes(const Direction direction) const
{
  if (!context_valid_ || ctx_.current_lanelets.empty()) {
    return {};
  }

  std::optional<lanelet::ConstLanelet> target_lanelet;
  if (direction == Direction::LEFT) {
    target_lanelet = ctx_.left_lanelet;
  } else if (direction == Direction::RIGHT) {
    target_lanelet = ctx_.right_lanelet;
  }
  if (!target_lanelet) {
    return {};
  }

  const auto & ego_pose = data_.self_odometry->pose.pose;

  // search forward from ego, plus the part of the target lanelet that is still ahead of it
  const double forward_length = std::invoke([&]() {
    const auto front_pose = bpp_utils::to_geom_msg_pose(
      target_lanelet->centerline().front().basicPoint(), target_lanelet.value());
    const double signed_distance =
      bpp_utils::getSignedDistance(front_pose, ego_pose, {target_lanelet.value()});
    return params_.forward_path_search_length + std::max(signed_distance, 0.0);
  });

  return data_.route_handler->getLaneletSequence(
    target_lanelet.value(), ego_pose, params_.backward_path_search_length, forward_length);
}

bool HighwayLaneChangeDecider::prepareLanes(
  const Direction direction, Lanes & lanes, LanesPolygon & polygon) const
{
  if (!context_valid_ || ctx_.current_lanelets.empty()) {
    return false;
  }
  lanes.ego_lane = ctx_.ego_lanelet;
  lanes.current = ctx_.current_lanelets;
  lanes.target = getAdjacentLanes(direction);  // may be empty: then no target-lane objects
  polygon = utils::createLanesPolygon(lanes);
  return true;
}

void HighwayLaneChangeDecider::filterOncomingObjects(PredictedObjects & objects) const
{
  const auto & ego_pose = data_.self_odometry->pose.pose;

  const auto is_same_direction = [&](const PredictedObject & object) {
    const auto & obj_pose = object.kinematics.initial_pose_with_covariance.pose;
    return !psc::isTargetObjectOncoming(ego_pose, obj_pose);
  };

  const auto is_stopped_object = [](const PredictedObject & object) {
    constexpr double min_vel_th = -0.5;
    constexpr double max_vel_th = 0.5;
    return psc::filter::velocity_filter(
      object.kinematics.initial_twist_with_covariance.twist, min_vel_th, max_vel_th);
  };

  // keep objects driving in ego's direction and stopped objects, drop oncoming traffic
  psc::filterObjects(objects, [&](const PredictedObject & object) {
    return is_same_direction(object) || is_stopped_object(object);
  });
}

bool HighwayLaneChangeDecider::filterTargetLaneObjects(
  const Lanes & lanes, const LanesPolygon & lanes_polygon, const ExtendedPredictedObject & object,
  const double dist_ego_to_current_lanes_center, const bool ahead_of_ego,
  const bool is_before_terminal, ExtendedPredictedObjects & leading_objects,
  ExtendedPredictedObjects & trailing_objects) const
{
  if (lanes.target.empty() || lanes_polygon.target.empty()) {
    return false;
  }

  const double vehicle_width = data_.vehicle_info.vehicle_width_m;

  const bool is_lateral_far = std::invoke([&]() {
    const double dist_object_to_current_lanes_center =
      autoware::experimental::lanelet2_utils::get_lateral_distance_to_centerline(
        lanes.current, object.initial_pose);
    const double lateral = dist_object_to_current_lanes_center - dist_ego_to_current_lanes_center;
    return std::abs(lateral) > (vehicle_width / 2.0);
  });

  const bool is_stopped = psc::filter::velocity_filter(
    object.initial_twist, -std::numeric_limits<double>::epsilon(),
    params_.stopped_object_velocity_threshold);

  if (is_lateral_far && is_before_terminal) {
    const bool overlapping_with_target_lanes =
      !boost::geometry::disjoint(object.initial_polygon, lanes_polygon.target);

    if (overlapping_with_target_lanes && !is_stopped) {
      if (ahead_of_ego) {
        leading_objects.push_back(object);
      } else {
        trailing_objects.push_back(object);
      }
      return true;
    }
  }

  return false;
}

FilteredLanesObjects HighwayLaneChangeDecider::filterObjects(
  const Lanes & lanes, const LanesPolygon & lanes_polygon) const
{
  if (!context_valid_) {
    return {};
  }

  PredictedObjects objects = *data_.dynamic_object;
  psc::filterObjectsByClass(objects, params_.target_object_types);
  if (objects.objects.empty()) {
    return {};
  }

  filterOncomingObjects(objects);
  if (objects.objects.empty()) {
    return {};
  }

  const auto & route_handler = *data_.route_handler;
  const auto & ego_pose = data_.self_odometry->pose.pose;

  const auto current_lanes_path =
    route_handler.getCenterLinePath(lanes.current, 0.0, std::numeric_limits<double>::max());
  if (current_lanes_path.points.empty()) {
    return {};
  }

  const double dist_ego_to_current_lanes_center =
    autoware::experimental::lanelet2_utils::get_lateral_distance_to_centerline(
      lanes.current, ego_pose);

  const auto terminal_position = route_handler.isInGoalRouteSection(lanes.ego_lane)
                                   ? route_handler.getGoalPose().position
                                   : current_lanes_path.points.back().point.pose.position;

  FilteredLanesObjects filtered;
  const auto reserve_size = objects.objects.size();
  filtered.current_lane_leading.reserve(reserve_size);
  filtered.current_lane_trailing.reserve(reserve_size);
  filtered.target_lane_leading.reserve(reserve_size);
  filtered.target_lane_trailing.reserve(reserve_size);
  filtered.others.reserve(reserve_size);

  for (const auto & object : objects.objects) {
    ExtendedPredictedObject ext_object(object);
    ext_object.dist_from_ego = autoware::motion_utils::calcSignedArcLength(
      current_lanes_path.points, ego_pose.position, ext_object.initial_pose.position);

    const bool before_terminal =
      utils::isBeforeTerminal(current_lanes_path, terminal_position, ext_object);
    const bool ahead_of_ego =
      utils::isAheadOfEgo(ego_pose, data_.vehicle_info, current_lanes_path, ext_object);

    if (
      filterTargetLaneObjects(
        lanes, lanes_polygon, ext_object, dist_ego_to_current_lanes_center, ahead_of_ego,
        before_terminal, filtered.target_lane_leading, filtered.target_lane_trailing)) {
      continue;
    }

    const bool is_moving = psc::filter::velocity_filter(
      ext_object.initial_twist, params_.stopped_object_velocity_threshold,
      std::numeric_limits<double>::max());

    const bool on_current_lanes =
      !lanes_polygon.current.empty() &&
      !boost::geometry::disjoint(ext_object.initial_polygon, lanes_polygon.current);

    if (is_moving && before_terminal && on_current_lanes) {
      if (ahead_of_ego) {
        filtered.current_lane_leading.push_back(ext_object);
      } else {
        filtered.current_lane_trailing.push_back(ext_object);
      }
      continue;
    }

    filtered.others.push_back(ext_object);
  }

  const auto closer_first = [](const auto & a, const auto & b) {
    return a.dist_from_ego < b.dist_from_ego;
  };
  const auto closer_behind_first = [](const auto & a, const auto & b) {
    return a.dist_from_ego > b.dist_from_ego;
  };

  std::sort(
    filtered.current_lane_leading.begin(), filtered.current_lane_leading.end(), closer_first);
  std::sort(
    filtered.current_lane_trailing.begin(), filtered.current_lane_trailing.end(),
    closer_behind_first);
  std::sort(filtered.target_lane_leading.begin(), filtered.target_lane_leading.end(), closer_first);
  std::sort(
    filtered.target_lane_trailing.begin(), filtered.target_lane_trailing.end(),
    closer_behind_first);

  return filtered;
}

double HighwayLaneChangeDecider::getDistanceToNextRegulatoryElement() const
{
  if (!context_valid_) {
    return 0.0;
  }

  const auto overall_graphs_ptr = data_.route_handler->getOverallGraphPtr();
  if (!overall_graphs_ptr) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "Overall routing graph is null.");
    return 0.0;
  }

  const auto & ego_pose = data_.self_odometry->pose.pose;
  const auto & current_lanelets = ctx_.current_lanelets;

  double distance = std::numeric_limits<double>::max();
  distance =
    std::min(distance, bpp_utils::getDistanceToNextIntersection(ego_pose, current_lanelets));
  distance = std::min(
    distance, bpp_utils::getDistanceToCrosswalk(ego_pose, current_lanelets, *overall_graphs_ptr));
  distance = std::min(
    distance, bpp_utils::traffic_light::getDistanceToNextTrafficLight(ego_pose, current_lanelets));

  // cap to threshold + buffer, the exact value beyond the threshold is irrelevant
  return std::min(distance, params_.minimum_distance_to_next_regulatory_element + 1.0);
}

bool HighwayLaneChangeDecider::isEgoOnHighway() const
{
  if (!context_valid_) {
    return false;
  }

  const auto & ego_lanelet = ctx_.ego_lanelet;

  if (utils::hasHighwayLikeTag(ego_lanelet)) {
    return true;
  }

  // no explicit tag: infer from speed limit, lane layout and regulatory elements
  const auto speed_limit = utils::getLaneletSpeedLimit(*data_.route_handler, ego_lanelet);
  if (!speed_limit || speed_limit.value() < params_.minimum_speed_limit_for_highway) {
    return false;
  }

  const bool has_left_lane = ctx_.left_lanelet.has_value();
  const bool has_right_lane = ctx_.right_lanelet.has_value();
  if (!has_left_lane && !has_right_lane) {
    return false;
  }

  // before the first lane change we need a lane to the left to be useful at all
  if (state_.lane_change_counter == 0 && !has_left_lane) {
    return false;
  }

  const double distance_to_next_regulatory_element = getDistanceToNextRegulatoryElement();
  if (distance_to_next_regulatory_element < params_.minimum_distance_to_next_regulatory_element) {
    return false;
  }

  return true;
}

double HighwayLaneChangeDecider::remainingTargetLaneLength(
  const Direction direction, const double required_length) const
{
  if (!context_valid_) {
    return 0.0;
  }

  const auto & target_lanelet =
    (direction == Direction::LEFT) ? ctx_.left_lanelet : ctx_.right_lanelet;
  if (direction == Direction::NONE || !target_lanelet) {
    return 0.0;
  }

  // searching further than 2x the required length never changes the decision
  return utils::getRemainingLaneLength(
    *data_.route_handler, target_lanelet.value(), data_.self_odometry->pose.pose,
    2.0 * std::max(required_length, 0.0));
}

double HighwayLaneChangeDecider::calculateMinimumOvertakingDistance() const
{
  const double base = params_.minimum_remaining_target_lane_length;
  const int completed_lane_changes = state_.lane_change_counter;
  if (completed_lane_changes <= 0) {
    return base;
  }
  // every additional lane further left raises the required remaining length
  return base *
         (1.0 + static_cast<double>(completed_lane_changes) * params_.overtaking_risk_factor);
}

// ---------------------------------------------------------------------------------------------
// evaluation entry point
// ---------------------------------------------------------------------------------------------

Direction HighwayLaneChangeDecider::evaluate()
{
  last_decision_info_.clear();
  trace_ = DecisionTrace{};  // DIAGNOSTIC INSTRUMENTATION
  trace_.evaluated = true;

  if (!context_valid_) {
    last_decision_info_ = "no context";
    trace_.early_exit = last_decision_info_;
    return Direction::NONE;
  }

  if (!isEgoOnHighway()) {
    last_decision_info_ = "not on highway";
    trace_.early_exit = last_decision_info_;
    return Direction::NONE;
  }

  // objects relative to the left lane; this also fills the current-lane objects
  {
    Lanes lanes;
    LanesPolygon polygon;
    if (prepareLanes(Direction::LEFT, lanes, polygon)) {
      const auto closest = utils::getClosestLaneletObjects(filterObjects(lanes, polygon));
      ctx_.current_lane_leading = closest.current_lane_leading;
      ctx_.current_lane_trailing = closest.current_lane_trailing;
      ctx_.left_lane_leading = closest.target_lane_leading;
      ctx_.left_lane_trailing = closest.target_lane_trailing;
    }
  }

  // objects relative to the right lane are only needed once ego has moved left
  if (state_.lane_change_counter > 0) {
    Lanes lanes;
    LanesPolygon polygon;
    if (prepareLanes(Direction::RIGHT, lanes, polygon)) {
      const auto closest = utils::getClosestLaneletObjects(filterObjects(lanes, polygon));
      if (!ctx_.current_lane_leading.exists) {
        ctx_.current_lane_leading = closest.current_lane_leading;
      }
      if (!ctx_.current_lane_trailing.exists) {
        ctx_.current_lane_trailing = closest.current_lane_trailing;
      }
      ctx_.right_lane_leading = closest.target_lane_leading;
      ctx_.right_lane_trailing = closest.target_lane_trailing;
    }
  }

  Direction result = Direction::NONE;
  switch (params_.decision_logic) {
    case DecisionLogic::MOBIL:
      result = evaluateMobil();
      break;
    case DecisionLogic::FSM:
      result = evaluateFsm();
      break;
    case DecisionLogic::HYBRID:
      result = evaluateHybrid();
      break;
    default:
      break;
  }
  trace_.result = to_string(result);  // DIAGNOSTIC INSTRUMENTATION
  return result;
}

// ---------------------------------------------------------------------------------------------
// MOBIL
// ---------------------------------------------------------------------------------------------

void HighwayLaneChangeDecider::resetMobilCounters()
{
  state_.mobil_approval_counter_left = 0;
  state_.mobil_approval_counter_right = 0;
}

Direction HighwayLaneChangeDecider::evaluateMobil()
{
  const double required_length = calculateMinimumOvertakingDistance();

  // LEFT
  const bool left_requested = isMobilLaneChangeRequested(Direction::LEFT);
  if (left_requested && ctx_.left_lanelet) {
    const double remaining = remainingTargetLaneLength(Direction::LEFT, required_length);
    if (remaining >= required_length) {
      RCLCPP_INFO(logger_, "MOBIL requests lane change LEFT.");
      resetMobilCounters();
      return Direction::LEFT;
    }
    last_decision_info_ = "left blocked: target lane too short";
  }

  // RIGHT (only back towards the original lane)
  if (state_.lane_change_counter > 0 && ctx_.right_lanelet) {
    if (isMobilLaneChangeRequested(Direction::RIGHT)) {
      RCLCPP_INFO(logger_, "MOBIL requests lane change RIGHT.");
      resetMobilCounters();
      return Direction::RIGHT;
    }
  }

  return Direction::NONE;
}

bool HighwayLaneChangeDecider::isMobilLaneChangeRequested(const Direction direction)
{
  ClosestLaneObject current_lane_leading;
  ClosestLaneObject current_lane_trailing;
  ClosestLaneObject target_lane_leading;
  ClosestLaneObject target_lane_trailing;

  if (direction == Direction::LEFT) {
    current_lane_leading = ctx_.current_lane_leading;
    target_lane_leading = ctx_.left_lane_leading;
    target_lane_trailing = ctx_.left_lane_trailing;
  } else if (direction == Direction::RIGHT) {
    current_lane_leading = ctx_.current_lane_leading;
    current_lane_trailing = ctx_.current_lane_trailing;
    target_lane_leading = ctx_.right_lane_leading;
    target_lane_trailing = ctx_.right_lane_trailing;
  } else {
    return false;
  }

  const auto & route_handler = *data_.route_handler;
  const auto & ego_pose = data_.self_odometry->pose.pose;
  const double ego_velocity = ctx_.ego_velocity;
  const auto & idm = params_.idm;
  const auto & current_lanelets = ctx_.current_lanelets;
  const auto & ego_lanelet = ctx_.ego_lanelet;

  const double ego_acc_current = utils::calculateEgoAccelerationWithOptionalLeader(
    ego_velocity, route_handler, current_lanelets, ego_pose, current_lane_leading, idm);

  double ego_acc_pre = 0.0;
  double ego_acc_post = 0.0;
  double relevant_follower_acc_pre = 0.0;
  double relevant_follower_acc_post = 0.0;
  ClosestLaneObject relevant_follower;

  MobilTrace & mt = direction == Direction::LEFT ? trace_.left : trace_.right;  // DIAGNOSTIC
  mt.evaluated = true;
  mt.ego_acc_current = ego_acc_current;

  if (direction == Direction::LEFT) {
    // ego: pre = a_c^Eur (asymmetric: never overtake on the right), post = a~_c
    if (!current_lane_leading.exists) {
      mt.no_current_leader = true;  // DIAGNOSTIC INSTRUMENTATION
      return false;                 // nothing to overtake
    }

    ego_acc_pre =
      calculateAsymmetricEgoAcceleration(ego_acc_current, ego_velocity, target_lane_leading);
    ego_acc_post = utils::calculateEgoAccelerationWithOptionalLeader(
      ego_velocity, route_handler, current_lanelets, ego_pose, target_lane_leading, idm);

    // new follower on the left lane: pre = a_n, post = a~_n
    if (target_lane_trailing.exists) {
      relevant_follower = target_lane_trailing;
      relevant_follower_acc_pre = utils::calculateTargetFollowerAccelerationPre(
        relevant_follower.object, route_handler, current_lanelets, target_lane_leading, idm,
        ego_lanelet);
      relevant_follower_acc_post = utils::calculateTargetFollowerAccelerationPost(
        ego_velocity, route_handler, current_lanelets, ego_pose, relevant_follower.object, idm,
        ego_lanelet);
    }
  } else {
    // ego: pre = a_c, post = a~_c^Eur
    ego_acc_pre = ego_acc_current;

    const double ego_acc_target_raw = utils::calculateEgoAccelerationWithOptionalLeader(
      ego_velocity, route_handler, current_lanelets, ego_pose, target_lane_leading, idm);

    // after moving right, the leader on the old lane must not be overtaken on the right
    ego_acc_post =
      calculateAsymmetricEgoAcceleration(ego_acc_target_raw, ego_velocity, current_lane_leading);

    // old follower on the current lane: pre = a_o, post = a~_o
    if (current_lane_trailing.exists) {
      relevant_follower = current_lane_trailing;

      const double follower_velocity = utils::getObjectVelocity(relevant_follower.object);
      const double follower_desired_velocity = utils::getDesiredVelocityByObjectType(
        relevant_follower.object, idm, route_handler, ego_lanelet);
      const double gap_follower_to_ego = utils::getGapEgoToObject(
        route_handler, current_lanelets, ego_pose, relevant_follower.object, false);

      relevant_follower_acc_pre = utils::calculateIdmAcceleration(
        follower_velocity, ego_velocity, gap_follower_to_ego, follower_desired_velocity, idm);

      if (current_lane_leading.exists) {
        const auto & relevant_leader = current_lane_leading.object;
        const double gap_follower_to_leader = utils::getGapBetweenObjects(
          route_handler, current_lanelets, relevant_follower.object, relevant_leader);
        relevant_follower_acc_post = utils::calculateIdmAcceleration(
          follower_velocity, utils::getObjectVelocity(relevant_leader), gap_follower_to_leader,
          follower_desired_velocity, idm);
      } else {
        relevant_follower_acc_post = utils::calculateIdmAccelerationFreeRoad(
          follower_velocity, follower_desired_velocity, idm);
      }
    }
  }

  // DIAGNOSTIC INSTRUMENTATION
  mt.ego_acc_pre = ego_acc_pre;
  mt.ego_acc_post = ego_acc_post;
  mt.follower_exists = relevant_follower.exists;
  mt.follower_acc_pre = relevant_follower_acc_pre;
  mt.follower_acc_post = relevant_follower_acc_post;

  const bool mobil_decision = evaluateMobilCriteria(
    direction, ego_acc_pre, ego_acc_post, relevant_follower_acc_pre, relevant_follower_acc_post,
    relevant_follower);

  const bool stable = isMobilConditionStable(mobil_decision, direction);
  mt.decision = mobil_decision;  // DIAGNOSTIC INSTRUMENTATION
  mt.stable = stable;
  mt.counter = direction == Direction::LEFT ? state_.mobil_approval_counter_left
                                            : state_.mobil_approval_counter_right;
  return stable;
}

double HighwayLaneChangeDecider::calculateAsymmetricEgoAcceleration(
  const double base_acc, const double ego_velocity,
  const ClosestLaneObject & left_lane_leader_candidate) const
{
  if (!left_lane_leader_candidate.exists) {
    return base_acc;
  }

  const auto & left_lane_leader = left_lane_leader_candidate.object;
  const double left_lane_lead_velocity = utils::getObjectVelocity(left_lane_leader);
  const double left_lane_lead_gap = utils::getGapEgoToObject(
    *data_.route_handler, ctx_.current_lanelets, data_.self_odometry->pose.pose, left_lane_leader,
    false);

  // acceleration ego would need to stay behind the leader on the left lane
  const double lowered_ego_acc = utils::calculateIdmAcceleration(
    ego_velocity, left_lane_lead_velocity, left_lane_lead_gap, params_.idm.desired_velocity_ego,
    params_.idm);

  const double v_crit = params_.mobil.mobil_params.critical_velocity_congestion;
  const bool no_congestion = left_lane_lead_velocity > v_crit;
  const bool ego_is_faster = ego_velocity > left_lane_lead_velocity;
  const bool lowered_acc_is_lower = lowered_ego_acc < base_acc;

  // in free-flowing traffic ego must not overtake on the right -> limit its acceleration
  if (no_congestion && ego_is_faster && lowered_acc_is_lower) {
    return std::min(base_acc, lowered_ego_acc);
  }
  return base_acc;
}

bool HighwayLaneChangeDecider::isMobilConditionStable(
  const bool mobil_decision, const Direction direction)
{
  int * counter = nullptr;
  switch (direction) {
    case Direction::LEFT:
      counter = &state_.mobil_approval_counter_left;
      break;
    case Direction::RIGHT:
      counter = &state_.mobil_approval_counter_right;
      break;
    case Direction::NONE:
    default:
      return false;
  }

  if (mobil_decision) {
    *counter += 1;
  } else {
    *counter = 0;
  }

  return *counter >= params_.mobil.min_approval_cycles;
}

bool HighwayLaneChangeDecider::evaluateMobilCriteria(
  const Direction direction, const double ego_acc_pre, const double ego_acc_post,
  const double relevant_follower_acc_pre, const double relevant_follower_acc_post,
  const ClosestLaneObject & relevant_follower_candidate) const
{
  const auto & mobil = params_.mobil.mobil_params;

  // DIAGNOSTIC INSTRUMENTATION: incentive and threshold, also when the safety test fails
  MobilTrace & mt = direction == Direction::LEFT ? trace_.left : trace_.right;
  mt.acc_sum = (ego_acc_post - ego_acc_pre) +
               mobil.politeness_factor * (relevant_follower_acc_post - relevant_follower_acc_pre);
  mt.threshold = direction == Direction::LEFT ? mobil.acc_threshold + mobil.acc_bias
                                              : mobil.acc_threshold - mobil.acc_bias;
  mt.safety_ok =
    !(relevant_follower_candidate.exists && relevant_follower_acc_post < -mobil.safe_braking);
  mt.incentive_ok = mt.acc_sum > mt.threshold;

  // safety criterion: the new follower must not brake harder than b_safe
  if (relevant_follower_candidate.exists && relevant_follower_acc_post < -mobil.safe_braking) {
    return false;
  }

  // incentive criterion with keep-right bias
  const double acc_sum =
    (ego_acc_post - ego_acc_pre) +
    mobil.politeness_factor * (relevant_follower_acc_post - relevant_follower_acc_pre);

  if (direction == Direction::LEFT) {
    return acc_sum > (mobil.acc_threshold + mobil.acc_bias);
  }
  if (direction == Direction::RIGHT) {
    return acc_sum > (mobil.acc_threshold - mobil.acc_bias);
  }
  return false;
}

// ---------------------------------------------------------------------------------------------
// hybrid: MOBIL + tracking of the overtaken vehicle
// ---------------------------------------------------------------------------------------------

bool HighwayLaneChangeDecider::hasOvertakenTargetObject()
{
  auto & tracked = state_.overtaken_object;
  if (!tracked.object_id) {
    trace_.return_right_status = "no tracked object";  // DIAGNOSTIC INSTRUMENTATION
    return true;
  }

  const double time_on_left_lane = (clock_->now() - state_.lane_change_finish_time).seconds();
  trace_.passing_elapsed = time_on_left_lane;  // DIAGNOSTIC INSTRUMENTATION

  // find the tracked object in the current object list
  std::optional<PredictedObject> tracked_object;
  for (const auto & object : data_.dynamic_object->objects) {
    if (autoware_utils::to_hex_string(object.object_id) == tracked.object_id.value()) {
      tracked_object = object;
      break;
    }
  }

  if (!tracked_object) {
    RCLCPP_INFO(logger_, "Overtaken object is no longer tracked -> treated as overtaken.");
    trace_.return_right_status = "target not tracked";  // DIAGNOSTIC INSTRUMENTATION
    return true;
  }

  const ExtendedPredictedObject ext_object(tracked_object.value());

  lanelet::ConstLanelet object_lanelet;
  if (!data_.route_handler->getClosestLaneletWithinRoute(
        ext_object.initial_pose, &object_lanelet)) {
    RCLCPP_INFO(logger_, "Overtaken object left the route -> treated as overtaken.");
    trace_.return_right_status = "target left route";  // DIAGNOSTIC INSTRUMENTATION
    return true;
  }

  const bool is_on_right_lane = std::any_of(
    tracked.right_lane_sequence.begin(), tracked.right_lane_sequence.end(),
    [&](const lanelet::ConstLanelet & ll) { return ll.id() == object_lanelet.id(); });
  if (!is_on_right_lane) {
    RCLCPP_INFO(logger_, "Overtaken object left the right lane -> treated as overtaken.");
    trace_.return_right_status = "target left right lane";  // DIAGNOSTIC INSTRUMENTATION
    return true;
  }

  const double signed_dist = utils::getGapEgoToObject(
    *data_.route_handler, ctx_.current_lanelets, data_.self_odometry->pose.pose, ext_object, true);

  if (time_on_left_lane >= params_.passing_timeout && signed_dist > 0.0) {
    state_.passing_timeout_triggered = true;
    RCLCPP_INFO(
      logger_, "Passing timeout (%.1f s) exceeded after %.1f s -> forcing return to the right.",
      params_.passing_timeout, time_on_left_lane);
    trace_.return_right_status = "passing timeout";  // DIAGNOSTIC INSTRUMENTATION
    return true;
  }

  const bool is_behind_with_gap = signed_dist < -params_.minimum_distance_to_trailing_vehicle;
  if (is_behind_with_gap) {
    RCLCPP_INFO(logger_, "Overtaken object is behind ego with sufficient gap.");
    trace_.return_right_status = "target behind with gap";  // DIAGNOSTIC INSTRUMENTATION
    return true;
  }

  trace_.return_right_status = "target not passed, signed gap " +  // DIAGNOSTIC
                               std::to_string(signed_dist);
  return false;
}

void HighwayLaneChangeDecider::storeOvertakenObject(
  const ClosestLaneObject & overtaken_object, const lanelet::ConstLanelet & object_lanelet)
{
  auto & tracked = state_.overtaken_object;

  if (!overtaken_object.exists) {
    tracked.object_id.reset();
    tracked.right_lane_sequence.clear();
    return;
  }

  const std::string new_id = autoware_utils::to_hex_string(overtaken_object.object.uuid);
  if (tracked.object_id && tracked.object_id.value() == new_id) {
    return;  // already tracked
  }

  RCLCPP_INFO(logger_, "Tracking new overtaken object %s.", new_id.substr(0, 8).c_str());
  state_.lane_change_finish_time = clock_->now();  // restart the passing clock
  tracked.object_id = new_id;
  // Preserve lane identity along the route without widening perception/object filtering.
  tracked.right_lane_sequence = utils::extendLaneCorridor(
    *data_.route_handler, data_.route_handler->getLaneletSequence(
                            object_lanelet, overtaken_object.object.initial_pose,
                            params_.overtaken_object_lane_sequence_backward,
                            params_.overtaken_object_lane_sequence_forward));
}

bool HighwayLaneChangeDecider::isReturnRightAllowed()
{
  if (state_.lane_change_counter <= 0 || !state_.is_lane_change_finished || !ctx_.right_lanelet) {
    trace_.return_right_status = "no completed left change / no right lanelet";  // DIAGNOSTIC
    return false;
  }

  const double hold_time = (clock_->now() - state_.lane_change_finish_time).seconds();
  if (hold_time < params_.fsm.min_hold_time_before_return) {
    trace_.return_right_status = "min hold time before return";  // DIAGNOSTIC
    return false;
  }

  return hasOvertakenTargetObject();
}

bool HighwayLaneChangeDecider::shouldOvertakeRightLaneLeadingVehicle(
  const double remaining_left_lane_length)
{
  const auto & right_lane_leading = ctx_.right_lane_leading;
  if (!right_lane_leading.exists || !ctx_.right_lanelet) {
    return false;
  }

  const double signed_dist = utils::getGapEgoToObject(
    *data_.route_handler, ctx_.current_lanelets, data_.self_odometry->pose.pose,
    right_lane_leading.object, true);

  const bool in_range =
    signed_dist > 0.0 && signed_dist < params_.maximum_distance_to_leading_vehicle;

  if (in_range && remaining_left_lane_length >= params_.minimum_remaining_target_lane_length) {
    // stay on the left lane and overtake this one as well
    storeOvertakenObject(right_lane_leading, ctx_.right_lanelet.value());
    return true;
  }
  return false;
}

Direction HighwayLaneChangeDecider::evaluateHybrid()
{
  const double required_length = calculateMinimumOvertakingDistance();
  const double remaining_left = remainingTargetLaneLength(Direction::LEFT, required_length);

  // ego must be noticeably below the permitted velocity for an overtake to make sense
  const auto speed_limit = utils::getLaneletSpeedLimit(*data_.route_handler, ctx_.ego_lanelet);
  const double permitted_max_vel =
    speed_limit ? std::min(data_.max_vel, speed_limit.value()) : data_.max_vel;
  const double diff_to_permitted_vel = permitted_max_vel - ctx_.ego_velocity;

  // DIAGNOSTIC INSTRUMENTATION
  trace_.required_length = required_length;
  trace_.remaining_left = remaining_left;
  trace_.permitted_max_vel = permitted_max_vel;
  trace_.diff_to_permitted_vel = diff_to_permitted_vel;
  trace_.left_gate_speed = diff_to_permitted_vel > params_.hybrid.minimum_diff_to_speed_limit;

  // LEFT via MOBIL
  const bool left_requested = isMobilLaneChangeRequested(Direction::LEFT);
  trace_.left_requested = left_requested;  // DIAGNOSTIC INSTRUMENTATION
  if (
    left_requested && ctx_.left_lanelet &&
    diff_to_permitted_vel > params_.hybrid.minimum_diff_to_speed_limit &&
    remaining_left >= required_length) {
    storeOvertakenObject(ctx_.current_lane_leading, ctx_.ego_lanelet);
    RCLCPP_INFO(logger_, "Hybrid requests lane change LEFT.");
    resetMobilCounters();
    return Direction::LEFT;
  }

  // RIGHT via MOBIL, gated by the overtaken-object tracking
  const bool can_return_right = isReturnRightAllowed();
  const bool right_requested = isMobilLaneChangeRequested(Direction::RIGHT);
  const bool overtake_next = shouldOvertakeRightLaneLeadingVehicle(remaining_left);
  // DIAGNOSTIC INSTRUMENTATION
  trace_.can_return_right = can_return_right;
  trace_.right_requested = right_requested;
  trace_.overtake_next = overtake_next;
  trace_.passing_timeout_triggered = state_.passing_timeout_triggered;

  if ((right_requested && can_return_right && !overtake_next) || state_.passing_timeout_triggered) {
    RCLCPP_INFO(logger_, "Hybrid requests lane change RIGHT.");
    resetMobilCounters();
    return Direction::RIGHT;
  }

  return Direction::NONE;
}

// ---------------------------------------------------------------------------------------------
// FSM
// ---------------------------------------------------------------------------------------------

Direction HighwayLaneChangeDecider::evaluateFsm()
{
  const auto & route_handler = *data_.route_handler;
  const auto & ego_pose = data_.self_odometry->pose.pose;
  const auto & fsm_params = params_.fsm;
  const double required_length = calculateMinimumOvertakingDistance();

  const auto & current_lane_leading = ctx_.current_lane_leading;
  const auto & left_lane_trailing = ctx_.left_lane_trailing;
  const auto & right_lane_trailing = ctx_.right_lane_trailing;

  const bool lead_vehicle_exists = current_lane_leading.exists;

  // headway times: host->leader (hnl), host->follower on the neighbour lanes (hnf)
  double range_hnl = kInf;
  double hwt_hnl = kInf;
  double hwt_hnf_left = kInf;
  double hwt_hnf_right = -1.0;

  if (lead_vehicle_exists) {
    range_hnl = utils::getGapEgoToObject(
      route_handler, ctx_.current_lanelets, ego_pose, current_lane_leading.object, false);
    hwt_hnl = range_hnl / ctx_.ego_velocity;
  }
  if (left_lane_trailing.exists) {
    const double gap = utils::getGapEgoToObject(
      route_handler, ctx_.current_lanelets, ego_pose, left_lane_trailing.object, false);
    hwt_hnf_left = gap / ctx_.ego_velocity;
  }
  if (right_lane_trailing.exists) {
    const double gap = utils::getGapEgoToObject(
      route_handler, ctx_.current_lanelets, ego_pose, right_lane_trailing.object, false);
    hwt_hnf_right = gap / ctx_.ego_velocity;
  }

  auto & fsm = state_.fsm;
  if (!fsm.initialized) {
    fsm.state = OvertakingState::NormalDriving;
    fsm.state_enter_time = clock_->now();
    fsm.initialized = true;
  }

  const auto transition_to = [&](const OvertakingState next) {
    if (fsm.state != next) {
      fsm.state = next;
      fsm.state_enter_time = clock_->now();
    }
  };

  const bool state_hold_ok =
    (clock_->now() - fsm.state_enter_time).seconds() >= fsm_params.min_state_hold_time;

  const auto left_lane_change_possible = [&]() {
    return hwt_hnf_left > fsm_params.safe_follower_headway_threshold && ctx_.left_lanelet &&
           remainingTargetLaneLength(Direction::LEFT, required_length) >= required_length;
  };

  switch (fsm.state) {
    case OvertakingState::NormalDriving: {
      if (
        lead_vehicle_exists && hwt_hnl < fsm_params.approach_headway_threshold &&
        range_hnl <= fsm_params.approach_range_threshold) {
        transition_to(OvertakingState::LeadVehicleDetectionAndApproaching);
      }
      break;
    }

    case OvertakingState::LeadVehicleDetectionAndApproaching: {
      if (!lead_vehicle_exists) {
        transition_to(OvertakingState::NormalDriving);
        break;
      }
      if (hwt_hnl <= fsm_params.overtake_headway_threshold) {
        if (left_lane_change_possible()) {
          RCLCPP_INFO(logger_, "FSM requests lane change LEFT (approaching).");
          return Direction::LEFT;
        }
        transition_to(OvertakingState::FollowingLeadVehicle);
      }
      break;
    }

    case OvertakingState::FollowingLeadVehicle: {
      if (!lead_vehicle_exists) {
        transition_to(OvertakingState::NormalDriving);
        break;
      }
      if (
        hwt_hnl <= fsm_params.overtake_headway_threshold && state_hold_ok &&
        left_lane_change_possible()) {
        RCLCPP_INFO(logger_, "FSM requests lane change LEFT (following).");
        return Direction::LEFT;
      }
      break;
    }

    case OvertakingState::Passing: {
      const double hold_time_after_left =
        (clock_->now() - state_.lane_change_finish_time).seconds();
      if (
        ctx_.right_lanelet && hwt_hnf_right > fsm_params.safe_follower_headway_threshold &&
        hold_time_after_left >= fsm_params.min_hold_time_before_return && state_hold_ok) {
        RCLCPP_INFO(logger_, "FSM requests lane change RIGHT.");
        return Direction::RIGHT;
      }
      break;
    }

    case OvertakingState::LeftLaneChange:
    case OvertakingState::RightLaneChange:
    default:
      break;  // a lane change is being executed
  }

  return Direction::NONE;
}

// ---------------------------------------------------------------------------------------------
// feedback from the node
// ---------------------------------------------------------------------------------------------

void HighwayLaneChangeDecider::onRequestSent(const Direction direction)
{
  if (!context_valid_ || direction == Direction::NONE) {
    return;
  }
  // AUTO/RIGHT may update the preferred route before the service response arrives.
  // Keep both the original corridor and the requested neighbour from the send-time pose.
  if (state_.original_lane_ids.empty()) {
    for (const auto & lane :
         utils::extendLaneCorridor(*data_.route_handler, ctx_.current_lanelets)) {
      state_.original_lane_ids.push_back(lane.id());
    }
  }
  auto & target_ids =
    direction == Direction::LEFT ? state_.left_target_lane_ids : state_.right_target_lane_ids;
  state_.request_source_lane_ids.clear();
  for (const auto & lane : utils::extendLaneCorridor(*data_.route_handler, ctx_.current_lanelets)) {
    state_.request_source_lane_ids.push_back(lane.id());
  }
  target_ids.clear();
  for (const auto & lane :
       utils::extendLaneCorridor(*data_.route_handler, getAdjacentLanes(direction))) {
    target_ids.push_back(lane.id());
  }
}

void HighwayLaneChangeDecider::onRequestAccepted(const Direction direction)
{
  state_.is_lane_change_finished = false;
  state_.lane_change_start_time = clock_->now();

  if (direction == Direction::LEFT) {
    state_.left_request_active = true;
    state_.right_request_active = false;
    if (params_.decision_logic == DecisionLogic::FSM) {
      state_.fsm.state = OvertakingState::LeftLaneChange;
      state_.fsm.state_enter_time = clock_->now();
    }
  } else if (direction == Direction::RIGHT) {
    state_.right_request_active = true;
    state_.left_request_active = false;
    if (params_.decision_logic == DecisionLogic::FSM) {
      state_.fsm.state = OvertakingState::RightLaneChange;
      state_.fsm.state_enter_time = clock_->now();
    }
  }
}

bool HighwayLaneChangeDecider::hasReachedTargetLane(const Direction direction) const
{
  if (!context_valid_) {
    return false;
  }

  const auto & target_ids =
    (direction == Direction::LEFT) ? state_.left_target_lane_ids : state_.right_target_lane_ids;
  if (direction == Direction::NONE || target_ids.empty()) {
    return false;
  }

  const auto ego_id = ctx_.ego_lanelet.id();
  // A downstream merge shared with the source corridor is not a lateral lane change.
  const auto & source_ids = state_.request_source_lane_ids;
  return std::find(target_ids.begin(), target_ids.end(), ego_id) != target_ids.end() &&
         std::find(source_ids.begin(), source_ids.end(), ego_id) == source_ids.end();
}

void HighwayLaneChangeDecider::onLaneChangeCompleted(const Direction direction)
{
  state_.lane_change_finish_time = clock_->now();

  if (direction == Direction::LEFT) {
    RCLCPP_INFO(logger_, "Lane change LEFT completed.");
    state_.left_request_active = false;
    state_.is_lane_change_finished = true;
    state_.left_target_lane_ids.clear();
    state_.lane_change_counter++;
    if (params_.decision_logic == DecisionLogic::FSM) {
      state_.fsm.state = OvertakingState::Passing;
      state_.fsm.state_enter_time = clock_->now();
    }
    return;
  }

  if (direction == Direction::RIGHT) {
    RCLCPP_INFO(logger_, "Lane change RIGHT completed.");
    state_.right_request_active = false;
    state_.right_target_lane_ids.clear();
    state_.passing_timeout_triggered = false;
    if (state_.lane_change_counter > 0) {
      state_.lane_change_counter--;
      state_.is_lane_change_finished = true;
    }
    if (state_.lane_change_counter == 0) {
      state_.original_lane_ids.clear();
    }
    // the last overtaken object is no longer relevant
    state_.overtaken_object.object_id.reset();
    state_.overtaken_object.right_lane_sequence.clear();
    if (params_.decision_logic == DecisionLogic::FSM) {
      state_.fsm.state = OvertakingState::NormalDriving;
      state_.fsm.state_enter_time = clock_->now();
    }
  }
}

void HighwayLaneChangeDecider::onAbort()
{
  RCLCPP_INFO(logger_, "Route reset accepted; preserving maneuver state until physical recovery.");
  state_.left_request_active = false;
  state_.right_request_active = false;
  state_.left_target_lane_ids.clear();
  state_.right_target_lane_ids.clear();
  resetMobilCounters();
  // A preferred-route change is not a physical lane change. In particular, retain the
  // counter, target and passing clock when AUTO is accepted while ego is still left.
}

bool HighwayLaneChangeDecider::hasReachedOriginalLane() const
{
  return context_valid_ && !state_.original_lane_ids.empty() &&
         std::find(
           state_.original_lane_ids.begin(), state_.original_lane_ids.end(),
           ctx_.ego_lanelet.id()) != state_.original_lane_ids.end();
}

void HighwayLaneChangeDecider::onRecoveryCompleted()
{
  RCLCPP_INFO(logger_, "Original lane physically reached; clearing maneuver state.");
  state_ = DecisionState();
  last_decision_info_.clear();
}

void HighwayLaneChangeDecider::reset()
{
  state_ = DecisionState();
  last_decision_info_.clear();
}

bool HighwayLaneChangeDecider::isLaneChangeActive() const
{
  return state_.left_request_active || state_.right_request_active;
}

std::string HighwayLaneChangeDecider::debugString() const
{
  std::ostringstream ss;
  ss << "logic=" << to_string(params_.decision_logic) << " counter=" << state_.lane_change_counter
     << " fsm=" << to_string(state_.fsm.state)
     << " mobil_cnt(L/R)=" << state_.mobil_approval_counter_left << "/"
     << state_.mobil_approval_counter_right;
  if (state_.overtaken_object.object_id) {
    ss << " overtaking=" << state_.overtaken_object.object_id->substr(0, 8);
  }
  if (context_valid_) {
    ss << std::fixed << std::setprecision(1) << " v_ego=" << ctx_.ego_velocity * 3.6 << "kmh"
       << " lane=" << ctx_.ego_lanelet.id() << " L=" << (ctx_.left_lanelet ? "y" : "n")
       << " R=" << (ctx_.right_lanelet ? "y" : "n");
    ss << " " << toDebug("cur_lead", ctx_.current_lane_leading) << " "
       << toDebug("cur_trail", ctx_.current_lane_trailing) << " "
       << toDebug("left_lead", ctx_.left_lane_leading) << " "
       << toDebug("left_trail", ctx_.left_lane_trailing) << " "
       << toDebug("right_lead", ctx_.right_lane_leading) << " "
       << toDebug("right_trail", ctx_.right_lane_trailing);
  }
  if (!last_decision_info_.empty()) {
    ss << " info=" << last_decision_info_;
  }
  return ss.str();
}

}  // namespace tum::highway_overtaking
