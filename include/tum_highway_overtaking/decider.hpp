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

#ifndef TUM_HIGHWAY_OVERTAKING__DECIDER_HPP_
#define TUM_HIGHWAY_OVERTAKING__DECIDER_HPP_

#include "tum_highway_overtaking/data_structs.hpp"

#include <rclcpp/rclcpp.hpp>

#include <string>

namespace tum::highway_overtaking
{

/**
 * @brief Decides whether ego should change lane on a motorway (MOBIL / FSM / hybrid).
 *
 * The decider runs outside the behavior_path_planner and has no ROS I/O of its own: the node
 * feeds it a PlannerData snapshot every cycle (update()), asks for a decision (evaluate())
 * and reports back what happened to the requested lane change (onRequestAccepted(),
 * onLaneChangeCompleted(), onAbort()).
 *
 * The decider never plans a path and never modifies the route itself. Requesting the lane
 * change (via manual_lane_change_handler) is the node's job.
 */
class HighwayLaneChangeDecider
{
public:
  HighwayLaneChangeDecider(
    const Parameters & parameters, rclcpp::Clock::SharedPtr clock, const rclcpp::Logger & logger);

  /// Derives the per-cycle context (ego lanelet, current lanes, neighbours) from the inputs.
  /// @return false if the inputs are incomplete or ego is not on the route.
  bool update(const PlannerData & data);

  /// Gates shared by every decision logic: motorway tag or speed limit, multi-lane road,
  /// distance to the next regulatory element.
  bool isEgoOnHighway() const;

  /// Runs object filtering and the configured decision logic.
  /// @return LEFT / RIGHT if a lane change should be requested now, NONE otherwise.
  Direction evaluate();

  // ------------------------------------------------------------------------------------------
  // feedback from the node about the requested lane change
  // ------------------------------------------------------------------------------------------

  /// Capture lane identities before the asynchronous handler can change the route.
  void onRequestSent(const Direction direction);

  /// The handler accepted the request: start the execution clock.
  void onRequestAccepted(const Direction direction);

  /// True if ego's closest route lanelet is one of the target lanelets of `direction`.
  bool hasReachedTargetLane(const Direction direction) const;

  /// Ego has arrived on the target lane.
  void onLaneChangeCompleted(const Direction direction);

  /// AUTO was accepted; cancel the pending request but retain physical maneuver state.
  void onAbort();

  /// Geometric confirmation of a return to the original lane corridor.
  bool hasReachedOriginalLane() const;

  /// Clear maneuver state only after the node confirms physical recovery.
  void onRecoveryCompleted();

  /// Full reset (new route).
  void reset();

  bool isLaneChangeActive() const;
  const DecisionState & state() const { return state_; }
  const EgoContext & context() const { return ctx_; }
  const Parameters & parameters() const { return params_; }
  const std::string & lastDecisionInfo() const { return last_decision_info_; }
  /// DIAGNOSTIC INSTRUMENTATION: trace of the last evaluate() call.
  const DecisionTrace & trace() const { return trace_; }

  /// One-line summary for debugging (state, FSM state, counters, closest objects).
  std::string debugString() const;

private:
  // --- data preparation ---
  lanelet::ConstLanelets getAdjacentLanes(const Direction direction) const;
  bool prepareLanes(const Direction direction, Lanes & lanes, LanesPolygon & polygon) const;
  FilteredLanesObjects filterObjects(const Lanes & lanes, const LanesPolygon & lanes_polygon) const;
  void filterOncomingObjects(PredictedObjects & objects) const;
  bool filterTargetLaneObjects(
    const Lanes & lanes, const LanesPolygon & lanes_polygon, const ExtendedPredictedObject & object,
    const double dist_ego_to_current_lanes_center, const bool ahead_of_ego,
    const bool is_before_terminal, ExtendedPredictedObjects & leading_objects,
    ExtendedPredictedObjects & trailing_objects) const;
  double getDistanceToNextRegulatoryElement() const;
  double remainingTargetLaneLength(const Direction direction, const double required_length) const;
  double calculateMinimumOvertakingDistance() const;

  // --- MOBIL ---
  Direction evaluateMobil();
  bool isMobilLaneChangeRequested(const Direction direction);
  double calculateAsymmetricEgoAcceleration(
    const double base_acc, const double ego_velocity,
    const ClosestLaneObject & left_lane_leader_candidate) const;
  bool isMobilConditionStable(const bool mobil_decision, const Direction direction);
  bool evaluateMobilCriteria(
    const Direction direction, const double ego_acc_pre, const double ego_acc_post,
    const double relevant_follower_acc_pre, const double relevant_follower_acc_post,
    const ClosestLaneObject & relevant_follower_candidate) const;
  void resetMobilCounters();

  // --- FSM ---
  Direction evaluateFsm();

  // --- hybrid (MOBIL + overtaken object tracking) ---
  Direction evaluateHybrid();
  bool hasOvertakenTargetObject();
  void storeOvertakenObject(
    const ClosestLaneObject & overtaken_object, const lanelet::ConstLanelet & object_lanelet);
  bool isReturnRightAllowed();
  bool shouldOvertakeRightLaneLeadingVehicle(const double remaining_left_lane_length);

  Parameters params_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_;

  PlannerData data_;
  EgoContext ctx_;
  DecisionState state_;
  bool context_valid_{false};
  std::string last_decision_info_;
  mutable DecisionTrace trace_;  // DIAGNOSTIC INSTRUMENTATION
  friend class HighwayLaneChangeDeciderTest;
};

}  // namespace tum::highway_overtaking

#endif  // TUM_HIGHWAY_OVERTAKING__DECIDER_HPP_
