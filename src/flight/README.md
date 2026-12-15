# PALS flight architecture

A routine chooses the next action. A **block** is one paired action.
Each drone runs its part through `Drone`. See the
[routines guide](../routines/README.md) for examples and
[troubleshooting](../routines/README.md#troubleshooting).

## Layers

| Layer | File | Handles | Keep elsewhere |
| --- | --- | --- | --- |
| 1. Physics | [`altitude_controller.py`](altitude_controller.py) | Takeoff ramp, descent rates and throttle | Routines and pairing |
| 2. Control node | [`pid_controller.py`](pid_controller.py) | Converts ROS messages to controller actions | Order of flight steps |
| 3. Drone | [`drone_controller.py`](drone_controller.py) | Flight, sensor checks and timing for one drone | Coordination with the other drone |
| 4. Protocol | [`coordination.py`](coordination.py) | `Leader` and `Follower`, shared start and end times, status checks, holds and `Action` registration | Individual blocks and flight control |
| 5. Blocks | [`actions.py`](actions.py) | Parameters, checks and duration for `Takeoff`, `MoveTo`, `MoveToAltitude` and `Land` | Physics and direct ROS commands |
| 6. Routines | [`../routines/*.py`](../routines/) | Order of blocks or `Drone` calls | Control, timing and sensor checks |

In the PID node, `FLYING` starts the takeoff ramp toward the height set on
`/pidrone/desired/takeoff_height`. A relative height target cancels the ramp.
`/pidrone/desired/land` starts descent. [Flight settings](../params/flight.yaml)
define `takeoff_rate`, `landing_rate`, `landing_final_rate` and `landing_slow_height_m`.

## Solo and paired routines

**Solo flight** uses `Drone` methods. `Drone.takeoff()` refuses takeoff
if the relay reported the other drone on `/pidrone/coordination/peer`
within the last `PEER_ATTACHED_SECONDS`.

**Paired flight** starts with both drones selected and one click on **Run**.
In `paired_*.py`, use `coordination.identity()` to choose the role, as in
[`paired_hover.py`](../routines/paired_hover.py).

- Drone1 proposes a plan through a `Leader` block.
- Drone2 checks the plan in `Follower(drone).run()`.
- When drone2 accepts, both drones follow the agreed start time.

This handshake synchronizes the drones. The dashboard has no synchronized
start or solo/paired switch. Its [relay](../../tools/dashboard/peer_relay.py)
forwards [plans](../msg/Plan.msg) and [status](../msg/PlanStatus.msg).

Use blocks for all timed motion, including `takeoff_at` and `land(check, deadline)`.
Never call `Drone` motion methods directly in a paired routine.

In flight, both drones land if they come closer than 0.5 m
(`coordination.MIN_SEPARATION_M`). See [paired settings](../params/coordination.yaml).

### Takeoff call flow

```
routine (drone1)   pair.takeoff(0.5)                → Leader.run('takeoff', [0.5], lead_s, hold_s)
coordination.py    plan, follower acceptance, wait for start, peer watch, hold window
actions.py         Takeoff.run(drone, start, end, params, check)
drone_controller   Drone.takeoff_at(height, start, end, check)
pid_controller     FLYING → AltitudeController.start_takeoff() toward /pidrone/desired/takeoff_height
```

Drone2 executes the same block from the plan.

## Adding a block

1. Put flight behavior, sensor checks, rates, settling and touchdown in
   `Drone`. Use the physics constants to update the timing method, such as
   `takeoff_seconds(height)`. Test in `test_routine_control.py`.
2. Add a class with `@register` in `actions.py`. Define time, height and
   speed limits and validation messages here. Test parameters, duration
   and rejection cases in `test_actions.py`.
3. Document the block in the [paired action reference](../routines/README.md#paired-actions).

Change `coordination.py` only if the handshake changes. Model new
`../routines/paired_*.py` files on `paired_hover.py`. Routines order the
blocks. The blocks and `Drone` handle targets, timing and checks.

### Block contract

| `coordination.Action` method | Caller | Requirement |
| --- | --- | --- |
| `prepare(drone, params)` | Leader | Convert routine arguments into plan parameters. Compute and send all shared targets and durations here. |
| `validate(drone, params)` | Both | Reject an invalid plan with `ValueError`. Let any `RuntimeError` from `Drone` pass through. |
| `duration(params)` | Both | Use only the parameters so both drones compute the same duration. |
| `run(drone, start, end, params, check)` | Both | Call exactly one `Drone` method. Pass in `check` and call `check()` every cycle inside that method. Raise `RuntimeError` on failure. |

By `end`, the drone must be `FLYING` with `lock_xy()` or `DISARMED` on the ground.

### Drone methods

Use `*_at(…, start, end, check)` only when timing must be exact. For
example, `takeoff_at` arms at `start`. Otherwise add `check=None` and
`deadline=None` to the existing method, as in `land(hold_xy, check, deadline)`.
Solo routines, paired blocks and error recovery can then share the same code.

See the [`Drone` reference](../routines/README.md#drone-methods) for `takeoff`,
`land`, `finish`, holds, moves, `move_to_at`, `move_to_altitude_at`,
`takeoff_seconds` and `landing_seconds`.

### Safety and compatibility

- Paired routines must use `from flight import actions` to register blocks.
  `Leader` and `Follower` refuse to start with an empty registry.
- Let errors reach `finally: drone.finish()` so the drone lands. Only
  `Drone.land` should disarm at touchdown. Do not add automatic disarm paths.
  See [repository guidance](../../AGENTS.md).
- All files here run on ROS Kinetic, Python 2.7 and older NumPy. Avoid
  f-strings and `math.isfinite`.
- The [tests](../../tests/) mirror layers 1–6 in order. They cover
  `test_altitude_controller.py`, `test_fusion.py`, `test_routine_control.py`,
  `test_coordination.py`, `test_actions.py` and `test_paired_transport.py`.
  Tests never arm or fly.
