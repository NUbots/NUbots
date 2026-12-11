# MPCDribblePath

## Description

Plans the ball's path for the dribble policy with model predictive control, so the policy is never asked for a turn
tighter, or a speed higher, than it can hold the ball through. It provides `DribbleTo` (a point on the field to dribble
to and a preferred ball speed) and runs the dribble policy through `skill::Walk`'s `BallSkill` task.

It plans the ball, not the robot: the dribble policy takes a ball velocity in the robot's yaw frame, so the ball is
modelled as a unicycle with the policy's limits on its speed and curvature. Every 0.1 s (however often `DribbleTo` is
emitted) it solves, in the robot's yaw frame, over 25 steps of 0.1 s:

```
state   s = (x, y, ψ, v, κ)       ball position, direction of travel, speed and curvature
input   a = (a_v, a_κ)            the change of speed and of curvature per second
step    (v, κ)⁺ = (v, κ) + a·dt,  (x, y, ψ)⁺ = RK4: ẋ = v cos ψ, ẏ = v sin ψ, ψ̇ = κ v

minimise  Σₖ w_position·ρ(‖pₖ − p*‖) + w_heading·g·(1 − cos(ψₖ − ψ*)) + w_speed·(vₖ − v*)² + w_curvature·κₖ²
           + w_rate·(a·dt)² + slack penalty

subject to  min_speed ≤ v ≤ max_speed,  |κ| ≤ 1 / min_turn_radius
            ‖pₖ − oⱼ‖² ≥ obstacle_radius² for each opponent j (soft)
```

- ρ(d) = δ²(√(1 + d²/δ²) − 1) is quadratic within `huber_delta` of the target and linear beyond.
- The speed and curvature limits are the dribble policy's as observed in NUSim (see `MPCDribblePath.yaml`); the speed
  bound starts at the policy's minimum, as it holds the ball still for commands under half of it.
- The plan starts from the ball's position and the command last sent: the ball keeps moving as it was told.

The command sent is the first step's speed in the direction of travel `command_lookahead` steps ahead, as the policy
turns the ball towards its command over a few steps. Within `arrive_radius` of the target, or for a speed under half the
minimum, the ball is held. If a solve fails or runs over `time_budget`, the ball is sent straight at the target at the
slowest dribble, turning no faster than the policy holds.

## Usage

Include this module and `skill::Walk` in the role and emit a `message::planning::DribbleTo` task.
`strategy::PlayBall` does when `dribble.planner` is on in `PlayBall.yaml` (the `nusim/robocup` role).

## Consumes

- `message::planning::DribbleTo` task
- `message::input::Sensors` for the robot's pose in the world
- `message::localisation::Field` to put the target in the world
- `message::localisation::Ball` for where the ball is
- `message::localisation::Robots` for opponents to keep the ball away from

## Emits

- `message::skill::BallSkill` task (`DRIBBLE`) with the planned ball velocity
- NUsight graphs of the command, speed and curvature, solve time, iterations and fallbacks

## Dependencies

- acados (with HPIPM and BLASFEO) and autodiff, through `shared/utility/ocp`
- Director
