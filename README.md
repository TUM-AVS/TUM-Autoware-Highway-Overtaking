# TUM Autoware Highway Overtaking Module

`tum_highway_overtaking` is a highway lane change / overtaking **decision** node for
[Autoware](https://github.com/autowarefoundation/autoware) (Autoware Universe 0.51 / Core 1.8,
ROS 2 Jazzy).

The node watches the traffic around ego on a motorway and decides *when* to change lane:
MOBIL, a headway-based FSM, or MOBIL+, which extends MOBIL with a speed-deficit gate, target
tracking, handover to successive targets and a passing timeout. It does **not** plan or drive
the lane change. Instead it shifts the route's preferred lane through Autoware's
`autoware_manual_lane_change_handler`; the upstream `lane_change_left` / `lane_change_right`
modules of the `behavior_path_planner` then plan and execute the manoeuvre with their own
safety, cancel and abort logic.

---

## How it works

```
                 ┌──────────────────────────────┐
 objects ──────▶ │                              │   set_preferred_lane (LEFT/RIGHT/AUTO)
 odometry ─────▶ │  tum_highway_overtaking      │ ─────────────────────────────────────▶ manual_lane_change_handler
 route ────────▶ │  (decider + state machine)   │                                                  │ set_preferred_primitive
 map ──────────▶ │                              │ ◀──── is_reroute_available ── behavior_path_planner   ▼
 op. mode ─────▶ └──────────────────────────────┘                                    ▲       mission_planner
                                                                                     │              │ route (same UUID,
                                                                                     └──────────────┘  shifted preferred lane)
```

1. Every cycle (`update_rate`) the decider derives ego's lanelet, the current lane sequence
   and the neighbouring lanes from its own `RouteHandler`, filters the predicted objects into
   *current-lane leading / trailing* and *left- / right-lane leading / trailing*, and runs the
   configured decision logic.
2. If a lane change is wanted, the node calls
   `manual_lane_change_handler/set_preferred_lane`. The handler moves the preferred lane of
   every route segment ahead of ego one lane to the side and hands the result to the
   `mission_planner`, which republishes the route with the **same UUID** (no module reset in
   the behavior_path_planner) and the **same goal**.
3. `lane_change_left` / `lane_change_right` see that ego is no longer on the preferred lane
   and perform the lane change when their safety check passes.
4. The node detects completion when ego reaches the requested lane corridor and the behavior
   planner releases execution. A waiting request times out after `lane_change_timeout`; an
   already running behavior is allowed to finish. Original and target corridors follow
   longitudinal route successors independently of the local object-search distance.
5. Returning to the right works the same way (`RIGHT`, or `AUTO` for the last shift so the
   original route is restored exactly).

Node state machine:

```
IDLE -> REQUEST_PENDING -> EXECUTING -> IDLE
                 | rejected              | timeout / take-over / highway exit
                 v                       v
              COOLDOWN <- RECOVERING <- ABORTING (request AUTO)
                            |
                 wait for physical return to the original lane
                 and for the behavior planner to release execution
```

Requests are only sent while `is_reroute_available` from the behavior_path_planner is `true`,
i.e. while no other behavior module (a running lane change, static obstacle avoidance, ...) is
approved. Both the handler and the mission planner reject the call otherwise.

### Decision logics (`highway_lane_change.decision_logic`)

| value | name in the paper | behaviour |
|---|---|---|
| `mobil` | MOBIL | Classic MOBIL with asymmetric (keep-right, no overtaking on the right) rule. Left when the incentive criterion holds for `min_approval_cycles` cycles and the new follower does not have to brake harder than `safe_braking`; right when MOBIL agrees and ego has moved left before. |
| `fsm` | headway-based FSM | State machine NormalDriving → LeadVehicleDetectionAndApproaching → FollowingLeadVehicle → LeftLaneChange → Passing → RightLaneChange, driven by headway times. |
| `hybrid` | MOBIL+ | MOBIL decides, plus: ego must be `minimum_diff_to_speed_limit` below the permitted velocity to go left; the overtaken vehicle is tracked and ego returns right only once it is passed with `minimum_distance_to_trailing_vehicle` gap (or after `passing_timeout`); a second slow vehicle within `maximum_distance_to_leading_vehicle` on the right lane keeps ego on the left. **Default.** |

Common gates (all logics): ego lanelet tagged as motorway *or* speed limit ≥
`minimum_speed_limit_for_highway`, a neighbouring same-direction lane exists, next traffic
light / crosswalk / intersection further than `minimum_distance_to_next_regulatory_element`,
and the target lane continues within the route for at least
`minimum_remaining_target_lane_length` (scaled by `overtaking_risk_factor` per lane further
left).

---

## Interface

### Subscriptions

| topic (remappable) | type | default remap |
|---|---|---|
| `~/input/vector_map` | `autoware_map_msgs/msg/LaneletMapBin` | `/map/vector_map` |
| `~/input/route` | `autoware_planning_msgs/msg/LaneletRoute` | `/planning/mission_planning/route` |
| `~/input/odometry` | `nav_msgs/msg/Odometry` | `/localization/kinematic_state` |
| `~/input/objects` | `autoware_perception_msgs/msg/PredictedObjects` | `/perception/object_recognition/objects` |
| `~/input/operation_mode_state` | `autoware_adapi_v1_msgs/msg/OperationModeState` | `/system/operation_mode/state` |
| `~/input/reroute_availability` | `tier4_planning_msgs/msg/RerouteAvailability` | `/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/output/is_reroute_available` |
| `~/input/shift_number` | `autoware_internal_debug_msgs/msg/Int32Stamped` | `/planning/mission_planning/manual_lane_change_handler/debug/shift_number` (optional cross-check) |

### Service client

| name (remappable) | type | default remap |
|---|---|---|
| `~/client/set_preferred_lane` | `tier4_external_api_msgs/srv/SetPreferredLane` | `/planning/mission_planning/manual_lane_change_handler/set_preferred_lane` |

### Publications (debug only)

| topic | type | content |
|---|---|---|
| `~/debug/state` | `autoware_internal_debug_msgs/msg/StringStamped` | node state, decision state, closest objects, last service message |
| `~/debug/decision_trace` | `autoware_internal_debug_msgs/msg/StringStamped` | JSON snapshots of the existing MOBIL evaluations and hybrid gates; no extra policy evaluation |
| `~/debug/processing_time_ms` | `autoware_internal_debug_msgs/msg/Float64Stamped` | cycle time |
| `~/debug/markers` | `visualization_msgs/msg/MarkerArray` | state text above ego, closest objects per role |

### Parameters

`config/highway_lane_change.param.yaml` is documented inline. Two things to know:

- **Every double needs a decimal point** (`4.0`, not `4`); otherwise the node aborts at start
  because rclcpp declares the parameters statically typed. `min_approval_cycles` and
  `highway_exit_reset_cycles` are integers and must stay integers.
- The node needs the vehicle dimensions (`autoware_vehicle_info_utils`, i.e.
  `vehicle_info.param.yaml`) and reads `max_vel` under the same key as
  `common.param.yaml` — pass both files to the node in the launch configuration. The package
  file also sets `max_vel` (33.33 m/s, as in the paper); load `common.param.yaml` after it
  (later files win) or remove that line to use the stack-wide value.

### Parameters used in the paper

The defaults in `config/highway_lane_change.param.yaml` are the settings of the simulation
evaluation in the accompanying paper. Only the scenarios with a 100 km/h ego speed limit used
27.78 m/s for `max_vel` and `desired_velocity_ego`.

| paper | parameter (below `highway_lane_change.`) | value |
|---|---|---|
| d_default, b_risk | `minimum_remaining_target_lane_length`, `overtaking_risk_factor` | 1000 m, 1.2 |
| request timeout / cooldown | `lane_change_timeout` / `abort_cooldown_duration` | 25 s / 3 s |
| FSM approach range / headway | `fsm_parameters.approach_range_threshold` / `approach_headway_threshold` | 150 m / 10 s |
| FSM overtake / follower headway | `fsm_parameters.overtake_headway_threshold` / `safe_follower_headway_threshold` | 4 s / 0.8 s |
| FSM state / passing dwell time | `fsm_parameters.min_state_hold_time` / `min_hold_time_before_return` | 0.2 s / 5 s |
| IDM a, b, T, s_0, δ | `idm_parameters.max_acceleration`, `comfortable_deceleration`, `safety_time_gap`, `minimum_distance`, `acceleration_exponent` | 1.5, 2, 1, 3, 4 |
| IDM desired speed ego | `idm_parameters.desired_velocity_ego` | 33.33 m/s (120 km/h) |
| IDM desired speed of other vehicles | lane speed limit (fallback `idm_parameters.desired_velocity_fast_vehicles`); trucks, buses and trailers use `desired_velocity_slow_vehicles` | 120 km/h (all simulated vehicles were cars) |
| MOBIL p, Δa_th, Δa_bias, b_safe | `mobil_parameters.politeness_factor`, `acc_threshold`, `acc_bias`, `safe_braking` | 0.5, 0.08, 0.14, 3 |
| consecutive approval cycles | `mobil_parameters.min_approval_cycles` | 7 |
| MOBIL+ d_pass / d_search | `minimum_distance_to_trailing_vehicle` / `maximum_distance_to_leading_vehicle` | 20 m / 80 m |
| passing timeout / holding period | `passing_timeout` / `fsm_parameters.min_hold_time_before_return` | 30 s / 5 s |
| speed-deficit margin | `hybrid_parameters.minimum_diff_to_speed_limit` | 2.77 m/s (≈ 10 km/h) |

---

## Integration into an Autoware stack

The package only depends on Autoware Universe / Core and ROS 2 packages. To use it in a full
stack:

1. Add the repository to your workspace (e.g. through your `.repos` file) and build it with
   colcon.
2. Declare the node in your planning launch configuration the way
   `launch/highway_lane_change.launch.xml` does: namespace `/planning`, the remaps from the
   interface tables above, and the parameter files `vehicle_info.param.yaml`,
   `common.param.yaml` (for `max_vel`, see [Parameters](#parameters)) and your copy of
   `config/highway_lane_change.param.yaml`.
3. Make sure `autoware_manual_lane_change_handler` is running (it provides the
   `set_preferred_lane` service) and that the `behavior_path_planner` launches the
   `LaneChangeLeft` and `LaneChangeRight` modules.

The node needs Autoware's rule-based planning, because it waits for `is_reroute_available`
from the `behavior_path_planner`. The `behavior_path_planner` configuration itself does not
change; the evaluated setup used `launch_modules: [StaticObstacleAvoidance, LaneChangeRight,
LaneChangeLeft]` with an unchanged `scene_module_manager.param.yaml`. Lane change *execution*
(prepare / lane changing durations, safety margins at motorway speed) is tuned in
`lane_change.param.yaml`.

---

## Testing

Planning simulation with a motorway map and dummy vehicles:

1. Before launching this node, exercise the mechanism by hand:
   ```bash
   ros2 service call /planning/mission_planning/manual_lane_change_handler/set_preferred_lane \
     tier4_external_api_msgs/srv/SetPreferredLane "{lane_change_direction: 0}"   # 0 = LEFT
   ```
   Ego must change lane. `{lane_change_direction: 2}` (AUTO) brings it back. If this does not
   work, the problem is in the handler / mission planner / lane change module, not here.
2. Launch the node (`ros2 launch tum_highway_overtaking highway_lane_change.launch.xml` or
   through your planning launch configuration) and watch
   ```bash
   ros2 topic echo /planning/highway_lane_change/debug/state
   ```
   and the markers in rviz. Set `require_autonomous_mode: false` if the simulation does not
   switch the operation mode to AUTONOMOUS.
3. Place a slow dummy vehicle ahead on the right lane; expect `IDLE → REQUEST_PENDING →
   EXECUTING → IDLE` with `counter=1`, then the return once the vehicle is passed.

Parameters have no dynamic reconfigure; restart the node after changes.

---

## Regression checks for persistent lanes and recovery

The regression suite uses a segmented two-kilometre, four-lane map. It checks completion
beyond the former 300 m request window, target identity beyond the former 500 m tracking
window, lateral target departure, original-lane recovery after multiple left changes,
accepted-but-unexecuted AUTO requests, busy/stale planner signals, stale handler messages,
and new-mission reset. Run in an Autoware workspace (Universe 0.51 / Core 1.8, ROS 2 Jazzy):

```bash
colcon build --packages-select tum_highway_overtaking --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select tum_highway_overtaking --ctest-args -R test_maneuver_recovery --output-on-failure
colcon test-result --verbose
```

Persistent corridors contain only longitudinal successors within the route; they do not
expand the object-filter region. Shared downstream merges are not counted as lateral lane
changes. The local `forward_path_search_length` can remain 300 m. The tracked-object forward
length seeds its corridor; it no longer defines a fixed tracking expiration distance.

A timed-out request is cancelled only while rerouting is available. A busy or unavailable
planner keeps ownership of execution. Recovery blocks new discretionary requests until the
car reaches the original corridor and rerouting is available again. The completion timestamp
therefore also waits for the planner, which can be later than the moment ego geometrically
reaches the target lane.

---

## Known limitations

- **No concurrent manual use of the rviz lane change panel.** If the handler reports a shift
  this node did not request, the node stays passive. A zero handler shift does not mean ego
  has returned: the node enters recovery and retains its maneuver state until the original
  lane is physically reached. Handler messages preceding the current request are ignored.
  Mixing both controllers is not supported.
- The handler answers `success` before the mission planner has accepted the preferred
  primitives. If the mission planner rejects (e.g. `Route UUID does not match`), no route
  update arrives; the node logs a warning and reverts after `lane_change_timeout`.
- `AUTO` restores the whole original route in one step. With `counter > 1` the node returns
  one lane at a time (`RIGHT`) and uses `AUTO` only for the last step.
- The `hasHighwayLikeTag()` attribute names (`location=highway`, `subtype=motorway`, ...)
  have not been verified against all map conventions; if a map uses different tags, the
  speed-limit fallback applies.
- Object filtering uses the object's *current* pose only (no predicted paths).
- A return can remain blocked by Autoware trajectory feasibility or safety checks. The node
  then stays in `RECOVERING`, with the original route requested and the target/counter
  retained, instead of reporting a return that did not happen.

---

## Authors

- Lukas Lüdemann
- Marvin Seegert

---

## Citation

A paper describing the module and its evaluation is under review. The citation will be added
here once it is published.

---

## License

Apache License 2.0, see [LICENSE](LICENSE). Copyright 2026 Technical University of Munich.
