# Vertical hold

Keeps the AUV at a constant depth (and later a constant altitude above the
seabed) automatically.

Vertical hold is **not an operation mode**. The operation mode (`MANUAL`,
`REFERENCE`, `AUTONOMOUS`) decides who controls the AUV. Vertical hold is a
separate setting that decides how z is controlled. Both are set independently,
so the AUV can for example be in `REFERENCE` with depth hold on.

| Hold type | What is kept constant | Status |
|---|---|---|
| `OFF` | Nothing, z comes from the normal guidance | Done |
| `DEPTH` | z in the odom frame (positive down) | Done in `REFERENCE` |
| `ALTITUDE` | Distance above the seabed, from the DVL | Not implemented, requests are rejected |

## How it works

```text
set_vertical_hold (service) ──> vertical_hold_node ──> vertical_hold/state
vertical_hold/adjust ─────────>        │
pose, killswitch ─────────────>        └────────────> vertical_hold/z_ref
                                                             │
joystick / reference filter ──> guidance/dp_quat ──> DP controller ──> wrench_input
                                                   (z replaced by z_ref)
```

1. A request on `set_vertical_hold` turns the hold on or off. By default
   (`capture_current: true`) the node holds the depth the AUV has right now.
   It can also be given an explicit setpoint.
2. While the hold is on, the node publishes the z to hold on
   `vertical_hold/z_ref` at a fixed rate.
3. The DP controller replaces the z of its desired pose with `z_ref`, so the
   normal guidance still controls x, y and orientation.
4. Messages on `vertical_hold/adjust` move the held depth, for example from
   the joystick heave triggers.

The node publishes the state on every change. The state topic is transient
local, so nodes that start later still get the current state.

### Rules

- The killswitch turns the hold off.
- Changing the operation mode does **not** turn the hold off.
- A request that fails (no fresh pose to capture, non-finite setpoint, unknown
  type, altitude) leaves the current hold unchanged.
- Each `adjust` message moves the setpoint by at most `max_adjust_step`.
- If `z_ref` stops arriving, the controller keeps the last value and logs a
  warning, instead of jumping back to the guidance z.

### Where the hold is applied

| Operation mode | Behaviour with hold on |
|---|---|
| `REFERENCE` | The controller uses `z_ref` as the desired z. |
| `AUTONOMOUS` | Not applied yet. Needs the reference filter to ignore z when checking if a waypoint is reached. |
| `MANUAL` | Not applied yet. Needs the controller to take over only the vertical force while the pilot drives the rest. |

Only `dp_adapt_backs_controller_quat` uses the hold. The Euler controller and
LOS guidance are not affected.

## Turning the hold on and off

There is no joystick or keyboard button for the hold yet; which button to
use has not been decided. Use these `ros2` commands (here with the `orca`
namespace; use `nautilus` for Nautilus).

Hold the current depth:

```bash
ros2 service call /orca/set_vertical_hold vortex_msgs/srv/SetVerticalHold \
  "{requested_vertical_hold: {hold_type: 1}}"
```

Hold a given depth, here z = 2.0 m:

```bash
ros2 service call /orca/set_vertical_hold vortex_msgs/srv/SetVerticalHold \
  "{requested_vertical_hold: {hold_type: 1, setpoint: 2.0}, capture_current: false}"
```

Turn the hold off:

```bash
ros2 service call /orca/set_vertical_hold vortex_msgs/srv/SetVerticalHold \
  "{requested_vertical_hold: {hold_type: 0}}"
```

Move the held depth by 5 cm (positive is deeper). Larger values are clamped
to `max_adjust_step`:

```bash
ros2 topic pub --once /orca/vertical_hold/adjust std_msgs/msg/Float64 "{data: 0.05}"
```

See the current hold and the depth being held:

```bash
ros2 topic echo /orca/vertical_hold/state \
  --qos-durability transient_local --qos-reliability reliable
ros2 topic echo /orca/vertical_hold/z_ref
```

`hold_type` values: `0` = off, `1` = depth, `2` = altitude (rejected for now).
The response has `success` and, when rejected, a `message` saying why.

## Joystick

The joystick has no hold button, but it reacts to the hold while in
`REFERENCE`:

| Input | Effect with depth hold on |
|---|---|
| Heave triggers | Move the held depth (published on `vertical_hold/adjust`) |
| Surge / sway | Rotated by yaw only, so pitch and roll cannot change the depth |

The joystick keeps its own reference z equal to the held depth, so turning the
hold off in `REFERENCE` does not make z jump. The joystick works as before when
the `vertical_hold_node` is not running.

## Interfaces

All names are relative to the drone namespace and come from
`auv_setup/config/robots/<drone>.yaml`.

| Name | Type | Direction |
|---|---|---|
| `set_vertical_hold` | `vortex_msgs/srv/SetVerticalHold` | Service |
| `vertical_hold/state` | `vortex_msgs/msg/VerticalHold` | Published (reliable, transient local) |
| `vertical_hold/z_ref` | `std_msgs/msg/Float64` | Published while the hold is on (reliable) |
| `vertical_hold/adjust` | `std_msgs/msg/Float64`, change in z [m], positive down | Subscribed (best effort) |
| `pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | Subscribed |
| `killswitch` | `std_msgs/msg/Bool` | Subscribed |

`VerticalHold.setpoint` is z [m] for `DEPTH` and the distance above the seabed
[m] for `ALTITUDE`.

## Parameters

`config/vertical_hold_params.yaml`:

| Parameter | Default | Meaning |
|---|---|---|
| `max_adjust_step` | `0.05` | Largest setpoint change [m] from one `adjust` message |
| `pose_timeout_s` | `0.5` | A pose older than this [s] cannot be captured |
| `publish_rate_ms` | `20` | Period of `z_ref` [ms] while the hold is on |

In the DP controller, `vertical_hold_z_ref_timeout_s` (default `0.5`) sets
when `z_ref` is considered stale.

## Running

The node is started together with the controller by
`ros2 launch auv_setup dp_quat.launch.py`. To run it alone:

```bash
ros2 launch vertical_hold vertical_hold.launch.py drone:=orca
```

See [Turning the hold on and off](#turning-the-hold-on-and-off) for the commands.

## Tests

```bash
colcon test --packages-select vertical_hold
colcon test-result --test-result-base build/vertical_hold --verbose
```

The unit tests cover the hold logic in `src/lib/vertical_hold.cpp`
(capturing, explicit setpoints, rejected requests, adjust clamping). The ROS
node is a thin wrapper around it.

## Planned

1. Apply the hold in `AUTONOMOUS`.
2. Apply the hold in `MANUAL`, with a separate depth controller for the
   vertical force.
3. `ALTITUDE` hold. Before this is safe, the DVL altitude needs a timeout,
   status checks, and correction for tilt and the DVL mounting position.
