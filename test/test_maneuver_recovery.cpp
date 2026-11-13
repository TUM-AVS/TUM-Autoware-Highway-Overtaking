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

#include <autoware_perception_msgs/msg/object_classification.hpp>

#include <gtest/gtest.h>
#include <lanelet2_core/LaneletMap.h>

#include <array>
#include <memory>
#include <vector>

namespace tum::highway_overtaking
{
namespace
{
// Two kilometres, four lanes, 100 m lanelets: longer than both original caches.
std::shared_ptr<RouteHandler> makeHighway()
{
  auto map = std::make_shared<lanelet::LaneletMap>();
  std::array<std::vector<lanelet::Point3d>, 5> points;
  lanelet::Id id = 1;
  for (int b = 0; b < 5; ++b) {
    for (int s = 0; s <= 20; ++s) {
      points[b].emplace_back(id++, 100.0 * s, 3.5 * b, 0.0);
    }
  }
  LaneletRoute route;
  route.uuid.uuid[0] = 1;
  route.start_pose.position.x = 10.0;
  route.start_pose.position.y = 1.75;
  route.start_pose.orientation.w = 1.0;
  route.goal_pose = route.start_pose;
  route.goal_pose.position.x = 1990.0;
  for (int s = 0; s < 20; ++s) {
    std::array<lanelet::LineString3d, 5> bounds;
    for (int b = 0; b < 5; ++b) {
      bounds[b] = lanelet::LineString3d(id++, {points[b][s], points[b][s + 1]});
      bounds[b].attributes()["type"] = "line_thin";
      bounds[b].attributes()["subtype"] = "dashed";
    }
    autoware_planning_msgs::msg::LaneletSegment segment;
    for (int l = 0; l < 4; ++l) {
      lanelet::Lanelet lane(id++, bounds[l + 1], bounds[l]);
      lane.attributes()["type"] = "lanelet";
      lane.attributes()["subtype"] = "road";
      lane.attributes()["location"] = "urban";
      lane.attributes()["one_way"] = "yes";
      lane.attributes()["speed_limit"] = "120";
      map->add(lane);
      autoware_planning_msgs::msg::LaneletPrimitive primitive;
      primitive.id = lane.id();
      primitive.primitive_type = "lane";
      segment.primitives.push_back(primitive);
      if (l == 0) segment.preferred_primitive = primitive;
    }
    route.segments.push_back(segment);
  }
  auto handler = std::make_shared<RouteHandler>(map);
  handler->setRoute(route);
  return handler;
}

PlannerData makeData(const std::shared_ptr<RouteHandler> & handler, double x, int lane)
{
  PlannerData data;
  data.route_handler = handler;
  auto odom = std::make_shared<Odometry>();
  odom->pose.pose.position.x = x;
  odom->pose.pose.position.y = 1.75 + 3.5 * lane;
  odom->pose.pose.orientation.w = 1.0;
  odom->twist.twist.linear.x = 25.0;
  data.self_odometry = odom;
  data.dynamic_object = std::make_shared<PredictedObjects>();
  data.max_vel = 33.33;
  data.vehicle_info.vehicle_width_m = 2.0;
  return data;
}
}  // namespace

class HighwayLaneChangeDeciderTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    if (!rclcpp::ok()) rclcpp::init(0, nullptr);
    handler = makeHighway();
    Parameters params;
    params.fsm.min_hold_time_before_return = 0.0;
    params.passing_timeout = 1000.0;
    decider = std::make_unique<HighwayLaneChangeDecider>(
      params, std::make_shared<rclcpp::Clock>(RCL_ROS_TIME), rclcpp::get_logger("test_decider"));
    ASSERT_TRUE(decider->update(makeData(handler, 10.0, 0)));
  }
  void trackTarget(double x, int lane)
  {
    autoware_perception_msgs::msg::PredictedObject object;
    object.object_id.uuid[0] = 42;
    object.kinematics.initial_pose_with_covariance.pose.position.x = x;
    object.kinematics.initial_pose_with_covariance.pose.position.y = 1.75 + 3.5 * lane;
    object.kinematics.initial_pose_with_covariance.pose.orientation.w = 1.0;
    object.kinematics.initial_twist_with_covariance.twist.linear.x = 25.0;
    objects = std::make_shared<PredictedObjects>();
    objects->objects.push_back(object);
    ClosestLaneObject target;
    target.exists = true;
    target.object = ExtendedPredictedObject(object);
    lanelet::ConstLanelet target_lane;
    ASSERT_TRUE(handler->getClosestLaneletWithinRoute(target.object.initial_pose, &target_lane));
    decider->storeOvertakenObject(target, target_lane);
  }
  void moveTarget(double x, int lane)
  {
    objects->objects[0].kinematics.initial_pose_with_covariance.pose.position.x = x;
    objects->objects[0].kinematics.initial_pose_with_covariance.pose.position.y = 1.75 + 3.5 * lane;
  }
  bool targetPassed() { return decider->hasOvertakenTargetObject(); }
  std::shared_ptr<RouteHandler> handler;
  std::unique_ptr<HighwayLaneChangeDecider> decider;
  std::shared_ptr<PredictedObjects> objects;
};

TEST_F(HighwayLaneChangeDeciderTest, CompletionBeyondOriginalSearchHorizon)
{
  decider->onRequestSent(Direction::LEFT);
  decider->onRequestAccepted(Direction::LEFT);
  ASSERT_TRUE(decider->update(makeData(handler, 1200.0, 0)));
  EXPECT_FALSE(decider->hasReachedTargetLane(Direction::LEFT));
  ASSERT_TRUE(decider->update(makeData(handler, 1200.0, 2)));
  EXPECT_FALSE(decider->hasReachedTargetLane(Direction::LEFT));
  ASSERT_TRUE(decider->update(makeData(handler, 1200.0, 1)));
  EXPECT_TRUE(decider->hasReachedTargetLane(Direction::LEFT));
  decider->onLaneChangeCompleted(Direction::LEFT);
  EXPECT_EQ(decider->state().lane_change_counter, 1);
}

TEST_F(HighwayLaneChangeDeciderTest, TargetRemainsTrackedBeyondFiveHundredMetres)
{
  trackTarget(50.0, 0);
  decider->onRequestSent(Direction::LEFT);
  decider->onRequestAccepted(Direction::LEFT);
  decider->onLaneChangeCompleted(Direction::LEFT);
  moveTarget(1240.0, 0);
  auto data = makeData(handler, 1200.0, 1);
  data.dynamic_object = objects;
  ASSERT_TRUE(decider->update(data));
  EXPECT_FALSE(targetPassed());
  EXPECT_FALSE(decider->state().passing_timeout_triggered);
  // Genuine lateral departure must still be distinguishable from longitudinal motion.
  moveTarget(1240.0, 2);
  EXPECT_TRUE(targetPassed());
}

TEST_F(HighwayLaneChangeDeciderTest, AbortDoesNotPretendEgoHasReturned)
{
  trackTarget(50.0, 0);
  decider->onRequestSent(Direction::LEFT);
  decider->onRequestAccepted(Direction::LEFT);
  decider->onLaneChangeCompleted(Direction::LEFT);
  ASSERT_TRUE(decider->update(makeData(handler, 1200.0, 1)));
  decider->onRequestSent(Direction::RIGHT);
  decider->onRequestAccepted(Direction::RIGHT);
  decider->onAbort();
  EXPECT_EQ(decider->state().lane_change_counter, 1);
  EXPECT_TRUE(decider->state().overtaken_object.object_id.has_value());
  EXPECT_FALSE(decider->hasReachedOriginalLane());
  ASSERT_TRUE(decider->update(makeData(handler, 1500.0, 0)));
  EXPECT_TRUE(decider->hasReachedOriginalLane());
  decider->onRecoveryCompleted();
  EXPECT_EQ(decider->state().lane_change_counter, 0);
  EXPECT_FALSE(decider->state().overtaken_object.object_id.has_value());
}

TEST_F(HighwayLaneChangeDeciderTest, NewMissionDiscardsOldCorridors)
{
  decider->onRequestSent(Direction::LEFT);
  decider->onRequestAccepted(Direction::LEFT);
  decider->reset();
  EXPECT_TRUE(decider->state().original_lane_ids.empty());
  EXPECT_FALSE(decider->hasReachedTargetLane(Direction::LEFT));
}

TEST_F(HighwayLaneChangeDeciderTest, MultiLaneRecoveryKeepsTheFirstOriginalLane)
{
  decider->onRequestSent(Direction::LEFT);
  decider->onRequestAccepted(Direction::LEFT);
  ASSERT_TRUE(decider->update(makeData(handler, 400.0, 1)));
  decider->onLaneChangeCompleted(Direction::LEFT);
  decider->onRequestSent(Direction::LEFT);
  decider->onRequestAccepted(Direction::LEFT);
  ASSERT_TRUE(decider->update(makeData(handler, 800.0, 2)));
  decider->onLaneChangeCompleted(Direction::LEFT);
  decider->onAbort();
  EXPECT_EQ(decider->state().lane_change_counter, 2);
  ASSERT_TRUE(decider->update(makeData(handler, 1200.0, 1)));
  EXPECT_FALSE(decider->hasReachedOriginalLane());
  ASSERT_TRUE(decider->update(makeData(handler, 1600.0, 0)));
  EXPECT_TRUE(decider->hasReachedOriginalLane());
}

class HighwayLaneChangeNodeTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    if (!rclcpp::ok()) rclcpp::init(0, nullptr);
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "--params-file", TEST_PARAM_FILE});
    options.parameter_overrides(
      {rclcpp::Parameter("wheel_radius", 0.3), rclcpp::Parameter("wheel_width", 0.2),
       rclcpp::Parameter("wheel_base", 2.7), rclcpp::Parameter("wheel_tread", 1.6),
       rclcpp::Parameter("front_overhang", 1.0), rclcpp::Parameter("rear_overhang", 1.0),
       rclcpp::Parameter("left_overhang", 0.2), rclcpp::Parameter("right_overhang", 0.2),
       rclcpp::Parameter("vehicle_height", 1.5), rclcpp::Parameter("max_steer_angle", 0.5),
       rclcpp::Parameter("require_autonomous_mode", false)});
    node = std::make_shared<HighwayLaneChangeNode>(options);
    node->timer_->cancel();
    handler = makeHighway();
    move(10.0, 0);
  }
  void move(double x, int lane) { ASSERT_TRUE(node->decider_->update(makeData(handler, x, lane))); }
  void startLeft()
  {
    node->decider_->onRequestSent(Direction::LEFT);
    node->decider_->onRequestAccepted(Direction::LEFT);
    node->active_direction_ = Direction::LEFT;
    node->node_state_ = HighwayLaneChangeNode::NodeState::EXECUTING;
    node->params_.lane_change_timeout = -1.0;  // execution clock has already expired
  }
  void planner(bool available, double age = 0.0)
  {
    auto status = std::make_shared<RerouteAvailability>();
    status->stamp = node->now() - rclcpp::Duration::from_seconds(age);
    status->availability = available;
    node->reroute_availability_ = status;
  }
  void execute() { node->handleExecuting(node->now()); }
  void recover() { node->handleRecovering(node->now()); }
  void beginRecovery()
  {
    node->node_state_ = HighwayLaneChangeNode::NodeState::ABORTING;
    node->pending_result_ = HighwayLaneChangeNode::ServiceResult{0, true, "AUTO accepted"};
    node->handleAborting(node->now());
    node->route_updated_since_request_ = true;
  }
  void leftCompleted()
  {
    node->decider_->onLaneChangeCompleted(Direction::LEFT);
    node->node_state_ = HighwayLaneChangeNode::NodeState::IDLE;
  }
  void handlerReset(bool stale = false)
  {
    auto shift = std::make_shared<Int32Stamped>();
    shift->stamp =
      stale ? node->last_request_time_ - rclcpp::Duration::from_seconds(1.0) : node->now();
    shift->data = 0;
    node->handler_shift_number_ = shift;
    node->handleIdle(node->now());
  }
  int counter() { return node->decider_->state().lane_change_counter; }
  std::string state() { return node->toString(node->node_state_); }
  std::shared_ptr<RouteHandler> handler;
  std::shared_ptr<HighwayLaneChangeNode> node;
};

TEST_F(HighwayLaneChangeNodeTest, ActivePlannerDefersTimeoutAndCompletion)
{
  startLeft();
  planner(false);
  execute();
  EXPECT_EQ(state(), "EXECUTING");
  move(1200.0, 1);
  planner(false);
  execute();
  EXPECT_EQ(counter(), 0);  // closest lane changed, but BPP still owns execution
  planner(true);
  execute();
  EXPECT_EQ(counter(), 1);
  EXPECT_EQ(state(), "IDLE");
}

TEST_F(HighwayLaneChangeNodeTest, WaitingRequestStillTimesOut)
{
  startLeft();
  planner(true);
  execute();
  EXPECT_EQ(state(), "ABORTING");
}

TEST_F(HighwayLaneChangeNodeTest, StalePlannerStatusCannotTriggerRouteChange)
{
  startLeft();
  planner(true, 5.0);
  execute();
  EXPECT_EQ(state(), "EXECUTING");
}

TEST_F(HighwayLaneChangeNodeTest, HandlerZeroCannotClearPhysicalDisplacement)
{
  startLeft();
  move(1200.0, 1);
  leftCompleted();
  handlerReset();
  EXPECT_EQ(counter(), 1);
  EXPECT_EQ(state(), "ABORTING");
}

TEST_F(HighwayLaneChangeNodeTest, StaleHandlerZeroDoesNotAbortAnOvertake)
{
  startLeft();
  move(1200.0, 1);
  leftCompleted();
  handlerReset(true);
  EXPECT_EQ(counter(), 1);
  EXPECT_EQ(state(), "IDLE");
}

TEST_F(HighwayLaneChangeNodeTest, AcceptedAutoDoesNotCompletePhysicalRecovery)
{
  startLeft();
  move(1200.0, 1);
  leftCompleted();
  beginRecovery();
  EXPECT_EQ(counter(), 1);
  EXPECT_EQ(state(), "RECOVERING");
}

TEST_F(HighwayLaneChangeNodeTest, RecoveryWaitsForLaneAndPlanner)
{
  startLeft();
  move(1200.0, 1);
  leftCompleted();
  beginRecovery();
  planner(true);
  recover();
  EXPECT_EQ(counter(), 1);
  EXPECT_EQ(state(), "RECOVERING");
  move(1500.0, 0);
  planner(false);
  recover();
  EXPECT_EQ(state(), "RECOVERING");
  planner(true);
  recover();
  EXPECT_EQ(counter(), 0);
  EXPECT_EQ(state(), "COOLDOWN");
}
}  // namespace tum::highway_overtaking
