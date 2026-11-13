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

#ifndef TUM_HIGHWAY_OVERTAKING__UTILS_HPP_
#define TUM_HIGHWAY_OVERTAKING__UTILS_HPP_

#include "tum_highway_overtaking/data_structs.hpp"

#include <autoware/route_handler/route_handler.hpp>

#include <autoware_internal_planning_msgs/msg/path_with_lane_id.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose.hpp>

#include <lanelet2_core/primitives/Lanelet.h>
#include <lanelet2_core/primitives/Polygon.h>

#include <optional>

namespace tum::highway_overtaking::utils
{
using autoware_internal_planning_msgs::msg::PathWithLaneId;
using geometry_msgs::msg::Point;
using geometry_msgs::msg::Pose;

// ---------------------------------------------------------------------------------------------
// map helpers
// ---------------------------------------------------------------------------------------------

/// Extend seeds through longitudinal successors within the route (never lateral neighbours).
/// Used for persistent lane identity, independently of the local object-search horizon.
/// Each lanelet is visited once, including on branching or cyclic maps.
lanelet::ConstLanelets extendLaneCorridor(
  const RouteHandler & route_handler, const lanelet::ConstLanelets & seeds);

/// True if the lanelet carries an attribute marking it as motorway / highway.
bool hasHighwayLikeTag(const lanelet::ConstLanelet & lanelet);

/// Speed limit of the lanelet from the traffic rules [m/s], nullopt if none is defined.
std::optional<double> getLaneletSpeedLimit(
  const RouteHandler & route_handler, const lanelet::ConstLanelet & lanelet);

/// Arc length ego can still drive on the lane sequence starting at `start_lanelet` and
/// following the route, capped at `max_length` (saves work on long routes).
double getRemainingLaneLength(
  const RouteHandler & route_handler, const lanelet::ConstLanelet & start_lanelet,
  const Pose & ego_pose, const double max_length);

// ---------------------------------------------------------------------------------------------
// IDM (Intelligent Driver Model)
// ---------------------------------------------------------------------------------------------

/// Free-road IDM acceleration.
double calculateIdmAccelerationFreeRoad(
  const double subject_velocity, const double desired_velocity, const IdmParameters & params);

/// Desired spacing s*.
double calculateDesiredSpacing(
  const double object_velocity, const double relative_velocity, const IdmParameters & params);

/// IDM acceleration with a leading vehicle.
double calculateIdmAcceleration(
  const double subject_velocity, const double lead_velocity, const double gap_distance,
  const double desired_velocity, const IdmParameters & params);

/// Object velocity magnitude [m/s].
double getObjectVelocity(const ExtendedPredictedObject & object);

/// Arc-length gap ego -> object along the centre line of `reference_lanelets`.
/// Unsigned by default (>= 1e-3); with `return_signed_distance` positive means ahead of ego.
double getGapEgoToObject(
  const RouteHandler & route_handler, const lanelet::ConstLanelets & reference_lanelets,
  const Pose & ego_pose, const ExtendedPredictedObject & object, const bool return_signed_distance);

/// Arc-length gap follower -> leader along the centre line of `reference_lanelets` (>= 1e-3).
double getGapBetweenObjects(
  const RouteHandler & route_handler, const lanelet::ConstLanelets & reference_lanelets,
  const ExtendedPredictedObject & following_object, const ExtendedPredictedObject & leading_object);

/// Desired velocity of an object: slow-vehicle constant for trucks/buses/trailers, otherwise
/// the speed limit of `lanelet` (fallback: fast-vehicle constant).
double getDesiredVelocityByObjectType(
  const ExtendedPredictedObject & object, const IdmParameters & params,
  const RouteHandler & route_handler, const lanelet::ConstLanelet & lanelet);

/// Ego IDM acceleration with an optional leader.
double calculateEgoAccelerationWithOptionalLeader(
  const double ego_velocity, const RouteHandler & route_handler,
  const lanelet::ConstLanelets & reference_lanelets, const Pose & ego_pose,
  const ClosestLaneObject & leader_candidate, const IdmParameters & params);

/// Acceleration of the follower on the target lane before ego changes lane.
double calculateTargetFollowerAccelerationPre(
  const ExtendedPredictedObject & target_follower, const RouteHandler & route_handler,
  const lanelet::ConstLanelets & reference_lanelets,
  const ClosestLaneObject & target_leader_candidate, const IdmParameters & params,
  const lanelet::ConstLanelet & lanelet);

/// Acceleration of the follower on the target lane after ego changed lane (ego is its leader).
double calculateTargetFollowerAccelerationPost(
  const double ego_velocity, const RouteHandler & route_handler,
  const lanelet::ConstLanelets & reference_lanelets, const Pose & ego_pose,
  const ExtendedPredictedObject & target_follower, const IdmParameters & params,
  const lanelet::ConstLanelet & lanelet);

// ---------------------------------------------------------------------------------------------
// object filtering helpers
// ---------------------------------------------------------------------------------------------

/// True if the object (or part of it) is before `terminal_position` along `path`.
bool isBeforeTerminal(
  const PathWithLaneId & path, const Point & terminal_position,
  const ExtendedPredictedObject & object);

/// True if the object is longitudinally ahead of ego along `path`
/// (`object.dist_from_ego` must be set).
bool isAheadOfEgo(
  const Pose & ego_pose, const VehicleInfo & ego_info, const PathWithLaneId & path,
  const ExtendedPredictedObject & object);

/// 2D footprint polygon of ego.
Polygon2d getEgoFootprint(const Pose & ego_pose, const VehicleInfo & ego_info);

/// Polygon of a lanelet sequence between two arc lengths (empty on failure).
lanelet::BasicPolygon2d createPolygon(
  const lanelet::ConstLanelets & lanes, const double start_dist, const double end_dist);

/// Polygons for current and target lanes.
LanesPolygon createLanesPolygon(const Lanes & lanes);

/// Picks the closest object per category from sorted filter output.
ClosestLanesObjects getClosestLaneletObjects(const FilteredLanesObjects & filtered_objects);

}  // namespace tum::highway_overtaking::utils

#endif  // TUM_HIGHWAY_OVERTAKING__UTILS_HPP_
