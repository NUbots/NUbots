# K1 robot data collection

What to run on the K1 and what to send back, for the mjlab motor and dynamics models and the ball-skill policies.
Two roles, both on `main` once the KeyboardSkills and MotorSysId pull requests are merged:

| Role             | Robot                          | Time    | Gives                                                  |
| ---------------- | ------------------------------ | ------- | ------------------------------------------------------ |
| `motorsysid`     | hanging from a rope            | ~20 min | the motors: real gains, delay, rotor inertia, friction |
| `keyboardskills` | on the ground, walk and skills | ~1 hour | the walk and the six ball skills on the real robot     |

Everything gets recorded by itself. Do the hanging test first: it matters most.

## Setup

```sh
git checkout main
./b target orinnx
./b configure --set_roles motorsysid keyboardskills
./b build
./b install -t -co -u booster <ROBOT_IP>
```

**Keep the `-co`.** It overwrites the robot's config files with the branch's. Without it the robot keeps its old
`DataLogging.yaml` and the recordings miss the motor commands, which makes them useless for the models. It also
replaces config edited on the robot itself, so note any such edits first.

**Ball size:** on the robot, set `ball: radius:` in `config/BallSkills.yaml` to the ball you use (the skills place
each detection on a sphere of this radius). Use the smallest ball you have: the policies trained on a small one.

| Ball   | Radius (m) |
| ------ | ---------- |
| size 3 | 0.0945     |
| size 4 | 0.103      |
| size 5 | 0.1095     |

## 1. Hanging: `./motorsysid`

It moves one joint at a time through steps, a sweep and a slow ramp (no policy), then all the leg joints together, and
records the commands next to the motors' response. Full instructions: `module/purpose/MotorSysId/README.md`.

- Hang the robot from **one rope tied to the handle on its back**, to something solid overhead (rope rated for 100 kg
  or more). Feet at least 20 cm off the floor with the legs hanging straight: the handle about 1.05 m up or more.
- It hangs tilted forward about 20 degrees and **will swing and spin** as the legs move. That's expected, the analysis
  uses the IMU. Don't steady it by hand; only catch it if it's about to hit something.
- **1 m clear all round**: the leg steps are fast. Nothing within reach of the feet, cables up the rope.
- Run `./motorsysid`, **press space** to start. About 19 minutes, then it holds still; `q` to quit.
- Keys: `space` pause / carry on, `n` skip the joint being tested, `q` finish early, `d` motors limp (emergency).
- It pauses by itself if a motor reaches 70 C, a joint gets stuck, or the robot stops sending joint data. Fix the
  cause, then `space`.

## 2. On the ground: `./keyboardskills`

Restart the role for each session below, so each one is its own recording. Write down for each: the start time, the
ball size, the surface, and roughly what was done when. Film the kicks and passes from the side, with tape marks on
the floor every metre. Keep a hand on the robot (or a harness) the first time each skill runs.

| Key             | Does                                                                                       |
| --------------- | ------------------------------------------------------------------------------------------ |
| `1`             | Walk                                                                                       |
| `2`             | Receive                                                                                    |
| `3`             | Dribble, holding the ball still; `w` to go                                                 |
| `4` / `5`       | Ground kick / air shot, at 2.5 m/s straight ahead (`start: kick:` in KeyboardSkills.yaml)  |
| `6` / `7`       | Directional first touch / first-time pass of the next pass                                 |
| `w` `s` `a` `d` | Walk: speed steps of 0.1 m/s. Ball skills: ball command steps of 0.2 m/s (x ahead, y left) |
| `z` `x`         | Walk: turn                                                                                 |
| `space`         | Zero the command (stop)                                                                    |
| arrows          | Head, while walking                                                                        |
| `q`             | Quit                                                                                       |

### 2a. Walk, scripted (about 80 s, 2 or 3 runs)

The same commands every run, so they can be replayed in simulation and compared exactly. On the robot, replace
`script: []` in `config/KeyboardSkills.yaml` with:

```yaml
script:
  [
    [20.0, "1"],
    [20.2, "space"],
    [25.0, "w"],
    [25.1, "w"],
    [25.2, "w"],
    [31.0, "space"],
    [34.0, "s"],
    [34.1, "s"],
    [34.2, "s"],
    [40.0, "space"],
    [43.0, "a"],
    [43.1, "a"],
    [48.0, "space"],
    [48.2, "d"],
    [48.3, "d"],
    [53.3, "space"],
    [56.0, "z"],
    [56.1, "z"],
    [56.2, "z"],
    [62.0, "space"],
    [62.2, "x"],
    [62.3, "x"],
    [62.4, "x"],
    [68.3, "space"],
    [71.0, "w"],
    [71.1, "w"],
    [71.2, "w"],
    [71.3, "w"],
    [71.4, "w"],
    [75.0, "space"],
    [75.2, "s"],
    [75.3, "s"],
    [75.4, "s"],
    [82.0, "space"],
  ]
```

Start the role with the robot ready as usual and step back. 20 s after startup it stands still for 5 s, walks forward
and back at 0.3 m/s (1.8 m), left and right at 0.2 m/s (1 m), turns on the spot both ways, then forward at 0.5 m/s
(2 m) and back. It needs about 2.5 m clear in front and 1.5 m to each side. The keys still work while it runs: `space`
stops, `q` quits. **Put `script: []` back afterwards**, or every later session will start walking by itself.

### 2b. Ball at measured spots (10 min)

1. Walk at zero (`1`, `space`), head straight.
2. Mark the point between the feet. Put the ball straight ahead at 0.5, 1, 1.5, 2, 3, 4 and 5 m, then at 1 and 2 m
   about 30 degrees left and right.
3. At each spot: 10 s with the robot still, then 10 s turning slowly on the spot (`z` / `x`).
4. Write down each position and the time, or say it on the video.

### 2c. Kicks (10-15 min)

1. Ground kick (`4`): ball 0.3-0.8 m in front of the robot, within about 20 degrees of straight ahead.
   - 5 kicks at 2.5 m/s (what `4` starts with).
   - 5 at 4 m/s: on the robot, set `kick: [4.0, 0.0]` under `start:` in `config/KeyboardSkills.yaml` and restart
     the role.
   - 5 at 5.5 m/s (`[5.5, 0.0]`), only if the earlier ones were clean. Put it back to `[2.5, 0.0]` afterwards.
2. Back to walk (`1`) after each kick.
3. Air shot (`5`): the same at 2.5 and 4 m/s.
4. Rest between sets of 5: feel the leg motors, and stop if one runs hot.

### 2d. Rolled passes (10 min)

Someone rolls the ball at the robot from 2, 3 and 5 m, some slow, some firm.

- Receive (`2`): about 10 passes.
- First-time pass (`7`, back to the passer): about 5.
- First touch (`6`, to the left): about 5.

### 2e. Dribble (5-10 min)

1. Ball at the feet, `3` (holds the ball), then `w` up to 0.4-0.6 m/s.
2. Straight runs of 5-10 s, then gentle curves (`a` / `d`).
3. Once straight runs work, kick out of the dribble (`4`).

## 3. What to send back

On your computer, copy the robot's recordings into `recordings/`:

```sh
./b retrieve <ROBOT_IP> recordings
```

Then zip and send:

- `recordings/motorsysid/`: the run folder (`<date>T<time>/`, about 250 MB) and the `.nbs` and `.nbs.idx` next to it.
- `recordings/keyboardskills/`: every `.nbs` **and** its `.nbs.idx`.
- The notes and videos, and how the robot was hung (rope length, where it was tied).

Quick checks before you pack up: the motor run's `summary.txt` shows non-zero torques, and a keyboardskills
`.nbs.idx` lists `message.actuation.ServoTargets`. If either is missing, tell me before the robot goes away.
