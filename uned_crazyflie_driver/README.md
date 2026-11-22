# uned_crazyflie_driver

`ament_python` package with the **two** driver nodes for the Crazyflie swarm — one per kind of robot — plus every Python module that is genuinely common to both.

## Nodes

- **`swarm_driver`** (`swarm_driver.py`, entry point registered in `setup.py`): `CFSwarmDriver`, connects to one or more **physical** Crazyflies via [`cflib`](https://github.com/Robotic-Park-Lab/crazyflie-lib-python) (lab fork). Instantiates one `crazyflie_agent.Crazyflie_ROS2` per drone (`scf=`).
- **`webots_driver`** (`webots_driver.py`): `CrazyflieWebotsDriver`, the flight controller for a **virtual** Crazyflie in Webots. Not a `ros2 run` node — it's loaded per-robot as a `webots_ros2_driver` plugin, referenced by class path from the URDF (`uned_crazyflie_config/resources/crazyflie.urdf`: `<plugin type="uned_crazyflie_driver.webots_driver.CrazyflieWebotsDriver">`), and driven by Webots calling `step()` once per simulation tick.

## Why two classes and not one (design note, 2026-08-22)

The obvious-looking unification — make `CrazyflieWebotsDriver` a thin wrapper that instantiates `Crazyflie_ROS2(..., webots_node=webots_node)` (there was a commented-out line doing exactly this in `webots_driver.py`, from an earlier, abandoned attempt) — was reconsidered from scratch for this pass and rejected, for a concrete reason, not by assumption:

`Crazyflie_ROS2` has no per-tick control loop. Physical Crazyflies fly themselves — Python only relays high-level commands to the onboard firmware via `cflib`'s `high_level_commander` (`take_off()`, `descent()`, `goalpose_callback()`, ... are all gated `if self.physical:` and end in a `scf.cf.high_level_commander.*` call). A Webots Crazyflie has no firmware to relay to: the entire flight controller — GPS/IMU/gyro sampling, the 12-stage cascaded PID chain (position -> velocity -> attitude -> rate), motor mixing, the whole `IPC_controller()` alternative, and the 4 relay-tuning helpers — has to run in Python instead, and it lives entirely in `CrazyflieWebotsDriver.step()` plus `IPC_controller()` and `update_*_relay()`. `Crazyflie_ROS2.virtualCrazyflie()` only ever *initializes* the Webots devices and PID objects (via `webots_bootstrap`, see below) — nothing in `crazyflie_agent.py` ever calls `.update()` on them or drives motors. Reviving the commented-out constructor call would silently produce a Crazyflie that never moves in Webots: `take_off()`/`goalpose_callback()`/etc. would set `self.target_pose` and then do nothing, because the physical-only branch that would act on it is skipped and no equivalent virtual branch exists in that class.

The two classes' formation-control logic also diverges for real, not cosmetically: `CrazyflieWebotsDriver.load_formation_params()`/`distance_gradient_controller()` support Sphere/Cone/Ellipsoid consensus geometries and `ML1`/`ML2`/`ML3` controller variants (via `multi_agent_pkg.lagrange_multipliers`); `Crazyflie_ROS2.load_formation_params()`/`task_formation_distance()` only implements plain distance consensus. Forcing these through one code path would mean picking one feature set and silently dropping the other.

## What actually was unified in this pass

Genuinely identical or near-identical code, extracted so it exists in exactly one place instead of two:

- **`driver_config.py`** -- `resolve_driver_config(config)`: both classes used to re-derive the same set of per-robot flags (`control_mode`, controller type -> IPC/PID, `physical`/`digital_twin`, `communication`/`threshold`, and the `*_enable` flags for `local_pose`/`local_twist`/`data_attitude`/`data_rate`/`data_motor`/`mars_data`/`data`) from `config` in their `__init__`/`init()` -- the physical side by direct dict access (`KeyError` if a key was missing), the Webots side defensively (`"key" in config`, with a fallback). Unified with the defensive style: same result when the keys are present (which they always are in real configs), no crash when they aren't. Fixed one real latent bug along the way: `CrazyflieWebotsDriver.init()` checked `"local_pose" in self.config` before reading `enable`, but then read `self.config['local_pose']['path']` unconditionally right after -- a `KeyError` if `local_pose` were ever fully absent. `resolve_driver_config()` defaults both safely. Since 2026-11-22 it also resolves `task` (`task_*` keys, always present with defaults) and again provides `controller_IPC`/`controller_PID`, which `Crazyflie_ROS2` reads (they had been dropped and the physical driver would have raised `KeyError`); `node` is optional.
- **`sensors.py`** -- `build_laserscan()`: was `Crazyflie_ROS2.publish_laserscan()` and `CrazyflieWebotsDriver.publish_laserscan_data()`, byte-for-byte identical bodies. `agent_removal_marker()`: the "degenerate `LINE_LIST` marker that erases a neighbour's RViz connection line" block, duplicated 4 times across the two files (`Crazyflie_ROS2.disconnected()`/`remove_agent()`, `CrazyflieWebotsDriver.remove_agent()`/`_disconnected()`), all with identical fields.
- **`webots_bootstrap.py`** (pre-existing, unchanged this pass): Webots motor/sensor initialization and the 12 cascaded `PIDController`s -- the real shared "virtual flight hardware" base, called from both `Crazyflie_ROS2.virtualCrazyflie()` and `CrazyflieWebotsDriver.init()`.
- **`agent.py`** / **`cmd_motion.py`** / **`pid_controller.py`** / **`pid_params.py`** (pre-existing, unchanged this pass): `Agent` (neighbour tracking, RViz markers) and `CMD_Motion` are already shared between both drivers; `PIDController` and `apply_controller_params()` likewise. Not the same classes as their namesakes in `uned_crazyflie_missions` -- those are deliberately simpler; see the comments in each file.

`crazyflie_ros2_test.py` (`Crazyflie_ROS2_TEST`) has been deleted: re-confirmed via a repo-wide grep that nothing instantiates it (only its own docstring mentioned the class name), and it wasn't registered as a `console_script`.

## Webots driver: state, formations, landing and stability (2026-11-22)

The `1042929` clean-up (2026-08-26) moved `CrazyflieWebotsDriver`'s state into three dictionaries, but left the formation code on the old attributes (`self.N`, `self.formation`, `self.pose`, `self.controller_type`, ...): every formation experience crashed in `load_formation_params()` before `initialize()` finished. This pass completes the migration. Where things live now:

| Container | Contents |
|---|---|
| `self.variables` | Run-time state: `pose`, `target_pose`, `target_twist`, `formation` (set by `formation_run`/`formation_stop`), `controller_type` (**the formation law**, e.g. `ML2_v`), `N` (1 + number of neighbours), event-trigger state (`trigger_ai`/`trigger_co`/`trigger_last_signal`), landing flags (`taking_off`, `landing`, `landed`, `ground_z`) and the shaped xy velocity reference `vref_xy`. |
| `self.driver_cfg` | Read-only configuration from `resolve_driver_config()`. `controller_type` there is the **low-level** controller (`pid`/`ipc`); the formation task is `task_type`, `task_role`, `task_enable`, `task_onboard` and `task_contr_*` (law, protocol, period, limits, gain, thresholds). These keys always exist, with defaults when the YAML has no `task`. |
| `self.publisher` / `self.subscriber` | ROS interfaces from `resolve_ros2_config()`, plus `goal_pose`, `global_error` and `event_fx/fy/fz` added by `load_formation_params()`. |

### Formation laws

- `multi_agent_config.load_formation_params()` parses `task.relationship` with `parse_relationship()`: `dronXX_d`, `line_px_py_pz_ux_uy_uz`, `sphere_R-x-y-z` / `origin_R-x-y-z` (the old `origin_R` form is read with the centre at (0, 0, 0)), `cone_a-c-x-y-z`, `ellipsoid_x-y-z_a-b-c`. It rejects at start-up a law without a compatible surface: `ML1`/`ML2` need a sphere or a cone, `ML3` only a sphere.
- `distance_gradient_controller()` (timer with period `task.controller.period`) and `pose_gradient_controller()` write their action through `publish_formation_target()` into `variables['target_pose']`/`variables['target_twist']`, which is what `step()` reads.
- `velocity_mode()`: the law drives velocities only when its name ends in `_v`. `_p` **and laws with no suffix** (`gradient`) drive the position loops. Before, a bare `gradient` with the formation active left the velocity reference frozen.
- `ML2` (PRF) publishes the projected position as `local_pose` (the real one stays on `local_pose_gt`) and uses `tangent_projector()`: the original formula for a sphere, `I - n nᵀ` from the surface normal for a cone.
- Fixes found along the way: uninitialised `distance` for `line`/`cone`/`ellipsoid` neighbours; `mrs_data_gt` modulus using `dx` twice; `ML3 _v` subtracting the position twice; `agent.variables` in `_disconnected()`. The `yaw` fixed at `0.0` in the distance law is kept on purpose (drones keep their heading); it is now an explicit argument.
- `Agent` (`agent.py`, shared with `Crazyflie_ROS2`) only needs `driver_cfg`, `id`, `agent_list`, `current_pose()` and `is_physical()` from its parent; both drivers implement the two methods.

### Landing

`take_land()` used to set `init_pose = False`, which made the next `step()` call `take_off()` again with the drone almost on the floor and loaded integrators (it flipped). Now `step()` stores the start height (`ground_z`), and `on_ground()` — less than `LAND_HEIGHT` (3 cm) above it with `|vz| < LAND_SPEED` (0.1 m/s) — stops the motors and resets every PID until the next `take_off`. Descent is limited to `LAND_DESCENT_SPEED` (0.3 m/s) and climb to `TAKEOFF_SPEED` (0.5 m/s).

### Stability with large setpoint jumps

All Webots worlds run with `basicTimeStep 20` (50 Hz). At that rate the rate loop has a small margin, and large setpoint jumps (a far waypoint, a formation order, fast descents that halve the thrust) made the oscillation grow until the drone flipped. Changes:

- `PIDController.update(dt, measurement=None)`: derivative on the measurement when `measurement` is given (no derivative kick when the reference jumps); filter factor `Td/(Td+Nd*dt)` (it was written `Td/(Td+Nd+dt)`); conditional-integration anti-windup when limits are set; `reset()`.
- The roll/pitch/yaw rate loops use derivative on the measurement.
- `shape_xy_velocity()`: horizontal velocity reference limited to `XY_SPEED_MAX` (0.5 m/s) in modulus and `XY_ACCEL_MAX` (1 m/s²) in rate of change.
- `webots_bootstrap`: vertical velocity reference limited to ±0.5 m/s (was ±1 m/s).

Validated in Webots: 3 m jumps with height changes (max tilt 8.7°, it flipped before), the six web-builder templates (ML2 dome from perturbed positions: Σ|global_error| 5.26 → 0.03 in 30 s; event-based ring; hybrid fleet; herding; 12-drone triangulated shield; single drone), all with max tilt < 9° and clean landings. The PID gains themselves are unchanged.

## Tests

Real unit tests for the code that is genuinely pure Python with no live ROS/`cflib`/Webots dependency, on top of the standard `ament_copyright`/`ament_flake8`/`ament_pep257` lint tests every package already has:

- **`test_driver_config.py`** (new): `resolve_driver_config()` checked against a real per-robot config block (`uned_crazyflie_config/resources/demo_individual_waypoints_webots.yaml`, `Robots.Robot01`), comparing its output field-by-field against a literal reproduction of *both* the old physical (non-defensive) and old Webots (defensive) derivation logic -- proving the unification changes nothing when the config is complete. Plus: IPC controller type sets the right flags, discrete communication reads the explicit threshold, a fully absent `local_pose` key defaults safely instead of raising (the latent bug above), and an entirely empty config never raises.
- **`test_sensors.py`** (new): `build_laserscan()` orders ranges back/left/front/right/back correctly, saturates above `MAX_RANGE` to infinity, and matches the original angle/range constants; `agent_removal_marker()` is the expected degenerate `LINE_LIST` marker.
- **`test_pid_controller.py`** (`pid_controller.py`): the proportional/integral/derivative response, that `UpperLimit`/`LowerLimit` saturate the output (and that `UpperLimit == 0.0` disables saturation entirely -- real behaviour of the code, not a bug), that the integral term uses the *previous* error rather than the one just set (also real, deliberate behaviour), the event-based trigger (`eval_threshold`) firing on a large enough delta and not re-firing right after, and the relay controller (`rele_update`) switching sign outside its band.
- **`test_pid_params.py`** (`pid_params.py`): `apply_controller_params()` against a fake `set_value` recorder and a fake message -- verifies the right firmware parameter group/suffix per axis type (position continuous vs. event-based, velocity, attitude, rate), and in particular the real firmware quirks that are easy to break by refactoring: the `x`/`y` axes both mapping to the shared `xyVelMax` parameter, and rate axes (`droll`/`dpitch`/`dyaw`) mapping to a firmware parameter name with the leading `d` stripped (`roll_kp`, not `droll_kp`).
- **`test_cmd_motion.py`** (`cmd_motion.py`): `CMD_Motion.ckeck_pose()` (sic -- real typo in the code, left as-is) leaves the pose untouched within its soft limit, only warns between the soft and hard limit, clamps to 85% of `xy_lim` (both signs) once past the hard limit, and never touches the Z axis (out of its scope).

- **`test_formation_config.py`** (new, 2026-11-22): `parse_relationship()` on every relationship format (including the old `origin_R`); `load_formation_params()` against a fake driver (`driver_cfg`/`variables` from the real resolvers, a `MagicMock` node) — the law goes to `variables['controller_type']`, `N` counts the neighbours, thresholds and publishers are set, the right timer is created; laws without a compatible surface are rejected; `resolve_driver_config()` defaults without `task`; and `Agent.gtpose_callback()` draws its marker from `parent.current_pose()`.
- **`test_pid_controller.py`** also covers (2026-11-22) derivative on measurement (no kick on a reference step), the corrected filter factor, anti-windup while saturated and `reset()`.

**Deliberately not unit-tested**, and why: `Agent` (partly covered since 2026-11-22 by `test_formation_config.py` with a fake parent; creates ROS subscriptions/publishers straight from `__init__`, and reads several fields off a live `parent` driver object -- mocking that faithfully would be more fragile than valuable), `Crazyflie_ROS2`/`CrazyflieWebotsDriver`/`CFSwarmDriver` themselves (full ROS nodes with a real dependency on `cflib`/Webots; testing the wiring meaningfully needs a running simulator or hardware, not a unit test -- though both were smoke-tested by direct instantiation against a real config file plus, for `CrazyflieWebotsDriver`, several `step()` iterations against faked device objects, as part of verifying this pass), and `webots_bootstrap.py` (needs a live Webots `Robot` object to initialize devices against).

## Dependencies from other lab repos

`multi_agent_pkg` (from `RoboticPark`) and `cflib` (no rosdep key, install separately -- see the lab fork linked above) must already be built/installed in the same workspace.
