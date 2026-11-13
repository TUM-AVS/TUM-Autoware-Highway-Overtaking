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

#include "tum_highway_overtaking/utils.hpp"

#include <autoware/lanelet2_utils/geometry.hpp>
#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware_utils/geometry/boost_polygon_utils.hpp>
#include <autoware_utils/geometry/geometry.hpp>

#include <autoware_perception_msgs/msg/object_classification.hpp>

#include <lanelet2_core/geometry/Polygon.h>
#include <lanelet2_traffic_rules/TrafficRules.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <initializer_list>
#include <limits>
#include <string>
#include <unordered_set>

namespace tum::highway_overtaking::utils
{

// ---------------------------------------------------------------------------------------------
// map helpers
// ---------------------------------------------------------------------------------------------

lanelet::ConstLanelets extendLaneCorridor(
  const RouteHandler & route_handler, const lanelet::ConstLanelets & seeds)
{
  lanelet::ConstLanelets corridor;
  std::unordered_set<lanelet::Id> visited;
  const auto append = [&](const lanelet::ConstLanelet & lane) {
    if (visited.insert(lane.id()).second) {
      corridor.push_back(lane);
    }
  };
  for (const auto & lane : seeds) {
    append(lane);
  }
  for (std::size_t i = 0; i < corridor.size(); ++i) {
    lanelet::ConstLanelets successors;
    route_handler.getNextLaneletsWithinRoute(corridor[i], &successors);
    for (const auto & lane : successors) {
      append(lane);
    }
  }
  return corridor;
}

bool hasHighwayLikeTag(const lanelet::ConstLanelet & lanelet)
{
  const auto equals_ignore_case = [](std::string a, std::string b) {
    std::transform(a.begin(), a.end(), a.begin(), [](unsigned char c) {
      return static_cast<char>(std::tolower(c));
    });
    std::transform(b.begin(), b.end(), b.begin(), [](unsigned char c) {
      return static_cast<char>(std::tolower(c));
    });
    return a == b;
  };

  const auto has_attr_value =
    [&](const char * key, const std::initializer_list<const char *> & allowed_values) -> bool {
    if (!lanelet.hasAttribute(key)) {
      return false;
    }
    const std::string value = lanelet.attribute(key).value();
    for (const auto * allowed : allowed_values) {
      if (equals_ignore_case(value, allowed)) {
        return true;
      }
    }
    return false;
  };

  if (has_attr_value("location", {"highway"})) {
    return true;
  }
  if (has_attr_value("subtype", {"highway", "motorway"})) {
    return true;
  }
  if (has_attr_value("road_type", {"highway", "motorway"})) {
    return true;
  }
  if (has_attr_value("highway", {"motorway", "trunk"})) {
    return true;
  }
  return false;
}

std::optional<double> getLaneletSpeedLimit(
  const RouteHandler & route_handler, const lanelet::ConstLanelet & lanelet)
{
  const auto traffic_rules_ptr = route_handler.getTrafficRulesPtr();
  if (!traffic_rules_ptr) {
    return std::nullopt;
  }

  const auto limit = traffic_rules_ptr->speedLimit(lanelet);
  const double speed_limit = limit.speedLimit.value();  // [m/s]
  if (speed_limit <= 0.0) {
    return std::nullopt;
  }
  return speed_limit;
}

double getRemainingLaneLength(
  const RouteHandler & route_handler, const lanelet::ConstLanelet & start_lanelet,
  const Pose & ego_pose, const double max_length)
{
  // follow the lane within the route, a bit further than needed so the cap is reached cleanly
  const double forward_search = std::max(max_length, 0.0) + 50.0;
  const auto sequence =
    route_handler.getLaneletSequence(start_lanelet, ego_pose, 0.0, forward_search);
  if (sequence.empty()) {
    return 0.0;
  }

  const auto path =
    route_handler.getCenterLinePath(sequence, 0.0, std::numeric_limits<double>::max());
  if (path.points.size() < 2) {
    return 0.0;
  }

  const double remaining = autoware::motion_utils::calcSignedArcLength(
    path.points, ego_pose.position, path.points.back().point.pose.position);

  return std::clamp(remaining, 0.0, forward_search);
}

// ---------------------------------------------------------------------------------------------
// IDM
// ---------------------------------------------------------------------------------------------

double calculateIdmAccelerationFreeRoad(
  const double subject_velocity, const double desired_velocity, const IdmParameters & params)
{
  const double safe_subject_velocity = std::max(subject_velocity, 0.0);
  const double safe_desired_velocity = std::max(desired_velocity, 1e-3);

  const double velocity_term =
    std::pow(safe_subject_velocity / safe_desired_velocity, params.acceleration_exponent);

  return params.max_acceleration * (1.0 - velocity_term);
}

double calculateDesiredSpacing(
  const double object_velocity, const double relative_velocity, const IdmParameters & params)
{
  const double safe_object_velocity = std::max(object_velocity, 0.0);
  const double safe_max_acceleration = std::max(params.max_acceleration, 1e-3);
  const double safe_comfortable_deceleration = std::max(params.comfortable_deceleration, 1e-3);

  const double sqrt_term = 2.0 * std::sqrt(safe_max_acceleration * safe_comfortable_deceleration);
  const double braking_term = (safe_object_velocity * relative_velocity) / sqrt_term;

  const double desired_spacing =
    params.minimum_distance + (safe_object_velocity * params.safety_time_gap) + braking_term;

  return std::max(params.minimum_distance, desired_spacing);
}

double calculateIdmAcceleration(
  const double subject_velocity, const double lead_velocity, const double gap_distance,
  const double desired_velocity, const IdmParameters & params)
{
  const double safe_subject_velocity = std::max(subject_velocity, 0.0);
  const double safe_lead_velocity = std::max(lead_velocity, 0.0);
  const double safe_gap_distance = std::max(gap_distance, 1e-3);
  const double safe_desired_velocity = std::max(desired_velocity, 1e-3);

  const double relative_velocity = safe_subject_velocity - safe_lead_velocity;

  const double velocity_term =
    std::pow(safe_subject_velocity / safe_desired_velocity, params.acceleration_exponent);

  const double desired_spacing =
    calculateDesiredSpacing(safe_subject_velocity, relative_velocity, params);

  const double distance_term = std::pow(desired_spacing / safe_gap_distance, 2.0);

  return params.max_acceleration * (1.0 - velocity_term - distance_term);
}

double getObjectVelocity(const ExtendedPredictedObject & object)
{
  return std::hypot(object.initial_twist.linear.x, object.initial_twist.linear.y);
}

double getGapEgoToObject(
  const RouteHandler & route_handler, const lanelet::ConstLanelets & reference_lanelets,
  const Pose & ego_pose, const ExtendedPredictedObject & object, const bool return_signed_distance)
{
  if (reference_lanelets.empty()) {
    return 1e-3;
  }

  const auto reference_path =
    route_handler.getCenterLinePath(reference_lanelets, 0.0, std::numeric_limits<double>::max());
  if (reference_path.points.empty()) {
    return 1e-3;
  }

  const double signed_distance = autoware::motion_utils::calcSignedArcLength(
    reference_path.points, ego_pose.position, object.initial_pose.position);

  if (return_signed_distance) {
    // never return exactly zero
    if (std::abs(signed_distance) < 1e-3) {
      return signed_distance >= 0.0 ? 1e-3 : -1e-3;
    }
    return signed_distance;
  }

  return std::max(std::abs(signed_distance), 1e-3);
}

double getGapBetweenObjects(
  const RouteHandler & route_handler, const lanelet::ConstLanelets & reference_lanelets,
  const ExtendedPredictedObject & following_object, const ExtendedPredictedObject & leading_object)
{
  if (reference_lanelets.empty()) {
    return 1e-3;
  }

  const auto reference_path =
    route_handler.getCenterLinePath(reference_lanelets, 0.0, std::numeric_limits<double>::max());
  if (reference_path.points.empty()) {
    return 1e-3;
  }

  const double signed_distance = autoware::motion_utils::calcSignedArcLength(
    reference_path.points, following_object.initial_pose.position,
    leading_object.initial_pose.position);

  return std::max(std::abs(signed_distance), 1e-3);
}

double getDesiredVelocityByObjectType(
  const ExtendedPredictedObject & object, const IdmParameters & params,
  const RouteHandler & route_handler, const lanelet::ConstLanelet & lanelet)
{
  using autoware_perception_msgs::msg::ObjectClassification;

  const auto label = object.classification.label;
  if (
    label == ObjectClassification::TRUCK || label == ObjectClassification::BUS ||
    label == ObjectClassification::TRAILER) {
    // slow vehicles are assumed to drive slowly regardless of the speed limit
    return params.desired_velocity_slow_vehicles;
  }

  // fast vehicles: assume they drive at the speed limit of the lane
  const auto speed_limit = getLaneletSpeedLimit(route_handler, lanelet);
  if (speed_limit) {
    return speed_limit.value();
  }

  return params.desired_velocity_fast_vehicles;
}

double calculateEgoAccelerationWithOptionalLeader(
  const double ego_velocity, const RouteHandler & route_handler,
  const lanelet::ConstLanelets & reference_lanelets, const Pose & ego_pose,
  const ClosestLaneObject & leader_candidate, const IdmParameters & params)
{
  if (leader_candidate.exists) {
    const double leader_velocity = getObjectVelocity(leader_candidate.object);
    const double gap_to_leader = getGapEgoToObject(
      route_handler, reference_lanelets, ego_pose, leader_candidate.object, false);
    return calculateIdmAcceleration(
      ego_velocity, leader_velocity, gap_to_leader, params.desired_velocity_ego, params);
  }

  return calculateIdmAccelerationFreeRoad(ego_velocity, params.desired_velocity_ego, params);
}

double calculateTargetFollowerAccelerationPre(
  const ExtendedPredictedObject & target_follower, const RouteHandler & route_handler,
  const lanelet::ConstLanelets & reference_lanelets,
  const ClosestLaneObject & target_leader_candidate, const IdmParameters & params,
  const lanelet::ConstLanelet & lanelet)
{
  const double target_follower_velocity = getObjectVelocity(target_follower);
  const double desired_velocity =
    getDesiredVelocityByObjectType(target_follower, params, route_handler, lanelet);

  if (target_leader_candidate.exists) {
    const auto & target_leader = target_leader_candidate.object;
    const double target_leader_velocity = getObjectVelocity(target_leader);
    const double gap =
      getGapBetweenObjects(route_handler, reference_lanelets, target_follower, target_leader);

    return calculateIdmAcceleration(
      target_follower_velocity, target_leader_velocity, gap, desired_velocity, params);
  }

  return calculateIdmAccelerationFreeRoad(target_follower_velocity, desired_velocity, params);
}

double calculateTargetFollowerAccelerationPost(
  const double ego_velocity, const RouteHandler & route_handler,
  const lanelet::ConstLanelets & reference_lanelets, const Pose & ego_pose,
  const ExtendedPredictedObject & target_follower, const IdmParameters & params,
  const lanelet::ConstLanelet & lanelet)
{
  const double gap_to_follower =
    getGapEgoToObject(route_handler, reference_lanelets, ego_pose, target_follower, false);
  const double desired_velocity_follower =
    getDesiredVelocityByObjectType(target_follower, params, route_handler, lanelet);

  return calculateIdmAcceleration(
    getObjectVelocity(target_follower), ego_velocity, gap_to_follower, desired_velocity_follower,
    params);
}

// ---------------------------------------------------------------------------------------------
// object filtering helpers
// ---------------------------------------------------------------------------------------------

bool isBeforeTerminal(
  const PathWithLaneId & path, const Point & terminal_position,
  const ExtendedPredictedObject & object)
{
  if (path.points.empty()) {
    return false;
  }

  const auto & obj_position = object.initial_pose.position;
  const auto dist_to_base_link =
    autoware::motion_utils::calcSignedArcLength(path.points, obj_position, terminal_position);

  // far away from the terminal: the centre point decides
  if (std::abs(dist_to_base_link) > object.shape.dimensions.x) {
    return dist_to_base_link >= 0.0;
  }

  double current_max_dist = std::numeric_limits<double>::lowest();
  for (const auto & polygon_p : object.initial_polygon.outer()) {
    const auto obj_p = autoware_utils::create_point(polygon_p.x(), polygon_p.y(), 0.0);
    const auto dist_obj_to_terminal =
      autoware::motion_utils::calcSignedArcLength(path.points, obj_p, terminal_position);
    current_max_dist = std::max(dist_obj_to_terminal, current_max_dist);
  }

  return current_max_dist >= 0.0;
}

bool isAheadOfEgo(
  const Pose & ego_pose, const VehicleInfo & ego_info, const PathWithLaneId & path,
  const ExtendedPredictedObject & object)
{
  const auto lon_dev = std::max(
    ego_info.max_longitudinal_offset_m + ego_info.rear_overhang_m, object.shape.dimensions.x);

  // far away: the centre point decides
  if (std::abs(object.dist_from_ego) > lon_dev) {
    return object.dist_from_ego >= 0.0;
  }

  if (path.points.empty()) {
    return object.dist_from_ego >= 0.0;
  }

  const auto & path_end = path.points.back().point.pose.position;

  const auto ego_footprint = getEgoFootprint(ego_pose, ego_info);
  auto ego_min_dist_to_end = std::numeric_limits<double>::max();
  for (const auto & ego_edge_point : ego_footprint.outer()) {
    const auto ego_edge = autoware_utils::create_point(ego_edge_point.x(), ego_edge_point.y(), 0.0);
    const auto dist_to_end =
      autoware::motion_utils::calcSignedArcLength(path.points, ego_edge, path_end);
    ego_min_dist_to_end = std::min(dist_to_end, ego_min_dist_to_end);
  }

  auto obj_min_dist_to_end = std::numeric_limits<double>::max();
  for (const auto & polygon_p : object.initial_polygon.outer()) {
    const auto obj_p = autoware_utils::create_point(polygon_p.x(), polygon_p.y(), 0.0);
    const auto dist_obj_to_end =
      autoware::motion_utils::calcSignedArcLength(path.points, obj_p, path_end);
    obj_min_dist_to_end = std::min(dist_obj_to_end, obj_min_dist_to_end);
  }

  return ego_min_dist_to_end - obj_min_dist_to_end >= 0.0;
}

Polygon2d getEgoFootprint(const Pose & ego_pose, const VehicleInfo & ego_info)
{
  return autoware_utils::to_footprint(
    ego_pose, ego_info.max_longitudinal_offset_m, ego_info.rear_overhang_m,
    ego_info.vehicle_width_m);
}

lanelet::BasicPolygon2d createPolygon(
  const lanelet::ConstLanelets & lanes, const double start_dist, const double end_dist)
{
  if (lanes.empty()) {
    return {};
  }

  const auto polygon_3d_opt = autoware::experimental::lanelet2_utils::get_polygon_from_arc_length(
    lanes, start_dist, end_dist);
  if (!polygon_3d_opt.has_value()) {
    return {};
  }

  return lanelet::utils::to2D(polygon_3d_opt.value()).basicPolygon();
}

LanesPolygon createLanesPolygon(const Lanes & lanes)
{
  LanesPolygon lanes_polygon;
  lanes_polygon.current = createPolygon(lanes.current, 0.0, std::numeric_limits<double>::max());
  lanes_polygon.target = createPolygon(lanes.target, 0.0, std::numeric_limits<double>::max());
  return lanes_polygon;
}

ClosestLanesObjects getClosestLaneletObjects(const FilteredLanesObjects & filtered_objects)
{
  ClosestLanesObjects closest;

  const auto pick = [](const ExtendedPredictedObjects & objects, ClosestLaneObject & out) {
    if (!objects.empty()) {
      out.exists = true;
      out.object = objects.front();
    }
  };

  pick(filtered_objects.current_lane_leading, closest.current_lane_leading);
  pick(filtered_objects.current_lane_trailing, closest.current_lane_trailing);
  pick(filtered_objects.target_lane_leading, closest.target_lane_leading);
  pick(filtered_objects.target_lane_trailing, closest.target_lane_trailing);
  pick(filtered_objects.others, closest.others);

  return closest;
}

}  // namespace tum::highway_overtaking::utils
