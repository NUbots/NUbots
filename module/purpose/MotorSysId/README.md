# MotorSysId

## Description

Motor system identification for the K1. With the robot **hanging** off the ground, it sends joint targets straight to the
motors (`BoosterLowCmd` in CUSTOM mode, 50 Hz, the policies' gains) following a fixed plan, and records the commands
next to the motors' response. No policy, walk or get-up runs: nothing else moves the robot.

One joint at a time, every other joint holding the home pose (the policies' default pose: knees bent, arms down):

| Test           | What it moves                                                               | Tells us                                  |
| -------------- | --------------------------------------------------------------------------- | ----------------------------------------- |
| steps          | square steps of three sizes up to 60% of the joint's test range, 0.6 s each | delay, step response, torque/speed limits |
| steps at 0.5 x | the same with kp and kd halved                                              | whether stiffness scales with the gains   |
| chirp          | a sine sweep from 0.2 to 8 Hz, 20 s, speed kept under 4 rad/s               | gains, damping, rotor inertia, delay      |
| ramp           | a slow triangle (0.2 rad/s) across most of the range                        | friction, gravity load                    |

Then all 12 leg joints together for 30 s (a sum of sines, the same every run), to check the joint-by-joint model on
coupled motion. Order: left leg, right leg, arms, head, then the legs together. The whole plan takes **about 19 min**
(the legs alone, which matter most, are done after 10). It prints its exact length at startup.

The test ranges in `MotorSysId.yaml` keep every joint well inside its limits, the hips opening outwards rather than
crossing, and the feet clear of each other.

## Before you start

These steps are for hanging the robot from a rope, which is the simplest setup. **A rigid frame bolted or clamped to the
torso would be better**, if you have one: the torso stays still, so the motion measured is the joint's alone and the
analysis doesn't have to take the swing back out using the IMU. The frame must hold only the torso, leave the legs, arms
and head free to move through their whole test range, and not flex or rock when a leg kicks. The same plan runs either
way. With a frame, skip the rope and swing advice below, but keep the feet off the floor and the space around it clear.

- **Hang the robot** from one rope tied to the handle on its back, to something solid overhead (a rope rated for 100
  kg or more: it carries 20 kg and jerks). Any length works; 0.5 to 1 m keeps it manageable.
- **Height:** with the legs hanging straight (motors off), the feet at least 20 cm off the floor. The lowest point is
  about 0.85 m below the handle, so the handle needs to be about 1.05 m up or more.
- It hangs tilted forward about 20 degrees, and it **will swing, rock and slowly spin** whenever a leg moves. That is
  expected: the analysis takes the torso's motion from the IMU. Before each joint it waits (up to 10 s) for the swing
  to die down. **Don't hold or steady it** while it runs (a hand on it pushes in ways nobody measures); only catch it
  if it is about to hit something.
- **Clear space:** about 1 m all round. The legs swing up to about 50 degrees forward at the hip, 25 degrees out to
  the side, and turn in and out, and the biggest steps are fast. Keep everything, hands included, out of that space
  while it runs, and nothing within reach of the feet (the frame, a wall, cables). Run any cable up the rope.
- Charge the battery: 20 minutes of motion.
- Keep someone at the keyboard ready to press `d` (motors go limp), or at the robot's own stop.

## Build and install

On your computer, NUbots branch `main`:

```sh
./b target orinnx
./b configure --set_roles motorsysid
./b build
./b install -t -co -u booster <ROBOT_IP>
```

`--set_roles` keeps any roles already on; `./b configure -i` lets you turn them off.

Keep the `-co` in the install: it overwrites the config files on the robot with the branch's. Without it the robot
keeps any older copy it has, and its `DataLogging.yaml` may not log the motor commands (this module's own record of
the run doesn't depend on it). It also replaces any config edited on the robot itself, so note those first.

## Run

On the robot, from the home directory (the robot can be in any mode; it is asked for PREP at startup and CUSTOM when
the run starts):

```sh
./motorsysid
```

It prints the plan and waits. **Press space to start.** It then asks the robot for CUSTOM mode, moves from wherever the
joints are to the home pose over 4 s, and works through the plan, logging a `SYSID n/total <joint> <test>` line as each
part starts and a status line every 10 s.

| Key     | Does                                                                          |
| ------- | ----------------------------------------------------------------------------- |
| `space` | Start; then pause (every joint holds where it is) and carry on                |
| `n`     | Skip the joint being tested: it goes back to the home pose, then the next one |
| `s`     | Status: how far through, the hottest motor so far                             |
| `q`     | Finish early: everything goes back to the home pose. `q` again quits          |
| `d`     | Damp now: the motors go limp (only if something is wrong)                     |

It pauses by itself, saying why, when a motor reaches 70 C, when a joint stays more than 0.6 rad from its target for
0.5 s (caught on the rope or a cable?), when the robot's joint state stops arriving, or when the robot leaves CUSTOM
mode. Fix the cause, then `space` to carry on, `n` to skip that joint or `q` to finish.

At the end it holds the home pose and prints a summary per joint (tracking error, peak torque estimate, peak speed,
peak temperature). Press `q` to quit; the robot goes back to PREP.

The status line shows the swing (how fast the torso turns, rad/s). If it swings or spins so much that it comes near
anything, make the steps smaller (`steps: amplitudes` in `config/MotorSysId.yaml` on the robot, for example
`[0.1, 0.3]`). To test fewer joints, delete them from `joints`. If the robot leaves CUSTOM mode as soon as the run
starts, Booster may be taking the 20 degree tilt for a fall: note it and send the log.

## What to send back

```sh
./b retrieve <ROBOT_IP> recordings
```

copies the robot's `recordings/` to `recordings/` here. Send:

- `recordings/motorsysid/<date>T<time>/`, one folder per run (about 250 MB for the full plan, zip it). It holds
  `meta.json` (the plan, gains, poses and a summary), `state.f32` (every joint sample), `command.f32` (every command
  sent), `segments.csv` (when each test ran, pauses included) and `summary.txt`.
- The `.nbs` and `.nbs.idx` of the same run, in `recordings/motorsysid/` (DataLogging's backup copy, with
  `BoosterLowCmd`, `RawSensors` and the log).
- How the robot was held: a rigid frame, or a rope (rope length, where on the handle it was tied, how high), and anything odd.

## Output

All times are seconds since the run started (`t0_clock_ns` / `t0_system_clock_ns` in `meta.json` give the clock
values to line them up with the `.nbs`). `state.f32` and `command.f32` are little-endian float32 rows, columns listed in
`meta.json`, joints in Booster JointIndexK1 order:

- `state.f32`, one row per `RawSensors` (500 Hz on the robot): `t`, then per joint `q`, `dq`, `tau_est` (Booster's
  torque estimate, `present_current`), `temperature`, then accelerometer, gyroscope and roll/pitch/yaw.
- `command.f32`, one row per command sent: `t`, the plan segment (-1 during a skip or early finish), then per joint
  `q_cmd`, `kp`, `kd`.

mjlab's `scripts/dribbling/sysid/fit_motor_sysid.py` checks a run and fits each joint's motor (stiffness and damping
against the gains sent, rotor inertia, friction, delay).

## Testing in NUSim

`nusim/motorsysid` runs the same plan in NUSim, starting by itself and quitting when done
(`config/bin/nusim/motorsysid/MotorSysId.yaml`). NUSim has no rope: the robot needs a scene that hangs it (a rope from a
handle, or the torso welded in the air), or it tests standing on the floor and the results mean nothing.

## Consumes

- `message::platform::RawSensors`: joint state, torque estimate, temperature, IMU
- `message::booster::BoosterModeState`: whether the robot is in CUSTOM mode

## Emits

- `message::booster::BoosterLowCmd`: the joint targets, kp and kd
- `message::booster::BoosterMode`: CUSTOM to start, PREP if CUSTOM never comes, DAMP on `d`

## Dependencies

- `platform::Booster::HardwareIO`
