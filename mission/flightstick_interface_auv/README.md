## Flightstick interface

A flight stick interface for manual control and reference sending of the AUV. Subscribes to Logitech Extreme 3D Pro inputs and publishes wrench commands (manual mode) or pose references (reference mode) depending on the active operation mode.

This is the Extreme 3D Pro counterpart to `joystick_interface_auv`, which serves the Xbox pad. The two use the same topics, services and operation modes. The Xbox pad stays the default everywhere; the flight stick is only used when asked for.

### Launching

Select the flight stick with the `controller` argument, on the topside launch:

```bash
ros2 launch auv_setup topside.launch.py controller:=flightstick
```

or on the sim launch:

```bash
ros2 launch stonefish_sim vortex_sim_launch.py scenario:=tacc controller:=flightstick
```

`controller` defaults to `xbox`, which runs `joystick_interface_auv` instead. Passing `flightstick` also sets `joy_node`'s global `deadzone` to `0.0`, because this package applies a deadzone per axis (see below). Left at the default of `0.15`, the two would stack.

**Do not launch this package separately alongside a launch that already starts a joystick interface.** Two interfaces would both subscribe to `/joy` and both publish `wrench_input`, and the Xbox one would read this stick through the wrong map. Use the `controller` argument instead.

Running the interface on its own, against a `joy_node` you started yourself:

```bash
ros2 launch flightstick_interface_auv flightstick_interface_auv.launch.py
```

#### Launch arguments

| Argument | Default | Description |
|---|---|---|
| `drone` | `nautilus` | Drone model — loads the matching config from `auv_setup/config/robots/<drone>.yaml` |
| `namespace` | `<drone>` | ROS namespace. Defaults to the drone name if left empty |
| `orientation_mode` | `euler` | Reference orientation representation: `euler` (publishes `ReferenceFilter` with RPY angles) or `quat` (publishes `ReferenceFilterQuat` with quaternion) |

The `orientation_mode` must match the reference filter used by the active DP controller. Use `euler` with the adaptive backstepping controller (`reference_filter_dp`) and `quat` with the PID controller (`reference_filter_dp_quat`).

### Axis mapping

| Axis | Physical control | Action |
|---|---|---|
| 0 | Stick left/right | **Sway** |
| 1 | Stick forward/back | **Surge** |
| 2 | Stick twist | **Yaw** |
| 3 | Throttle lever | *unmapped* |
| 4 | Hat left/right | *unmapped* |
| 5 | Hat up/down | **Pitch** |

`joy_node` negates every analog axis to reach the ROS convention, so forward, left and up all read positive. Nothing on this stick needs an `invert`.

The hat is a digital 8-way switch, not a potentiometer — axes 4 and 5 only ever hold `-1.0`, `0.0` or `+1.0`, and `joy_node` deliberately routes hat axes around its deadzone code.

### Button mapping

| Button | Action |
|---|---|
| **1** (trigger) | *unmapped* |
| **2** (thumb) | *unmapped* |
| **3** | Heave down |
| **4** | Heave up |
| **5** | Roll left |
| **6** | Roll right |
| **7** | *unmapped* |
| **8** | *unmapped* |
| **9** | Autonomous mode |
| **10** | Reference mode (joystick incrementally updates the pose reference sent to the DP controller) |
| **11** | Manual mode (direct wrench from joystick axes) |
| **12** | Toggle software killswitch |

Button numbers match the ones moulded into the stick: 1 and 2 on the stick itself, 3–6 on the stick head, 7–12 on the base.

Buttons 9–12 act once per press. Holding one down does not repeat it.

In **reference mode**, movement is expressed in the body frame and rotated into the world frame before being added to the desired pose, exactly as in `joystick_interface_auv`.

### Deadzones

`joy_node` exposes a single global `deadzone` applied to every analog axis, which does not suit this stick: the twist axis rests off-centre and needs a wider band than the stick.

So run `joy_node` with `deadzone: 0.0` and tune the per-axis values in this package instead:

| Parameter | Default | Axis |
|---|---|---|
| `deadzone_stick_x` | `0.15` | Stick left/right (sway) |
| `deadzone_stick_y` | `0.15` | Stick forward/back (surge) |
| `deadzone_twist` | `0.30` | Stick twist (yaw) |

Each deadzone rescales what is left, so the axis still reaches full `±1.0` at the end of its travel. The hat never passes through a deadzone.

`deadzone_twist` is the largest of the three because the stick has mechanical crosstalk: pushing sideways for sway puts enough torque on the twist axis to command yaw at the same time. Raise it further if sway still turns the AUV, lower it if yaw feels unresponsive.

### Config

Gains for both manual wrench output and reference increments are set in `config/param_flightstick_interface_auv.yaml`:

- `joystick_*_gain` — scales raw axis/button input to force/torque in manual mode
- `guidance_*_gain` — scales input to position/orientation increments in reference mode
- `debounce_duration` — minimum seconds between mode/killswitch button actions
- `deadzone_*` — per-axis deadzones, see above
