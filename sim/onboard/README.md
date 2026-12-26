# NiuNiu walking policy: firmware interface

This folder is what the firmware embeds and tests against. `sim/env.py` is the training code these rules come from;
`check_vectors.py` is a plain-numpy reference of everything below (clock, observation builder, network) that reads only the
JSON files, and it reproduces the test vectors to float32 precision.

The policy on the robot is `niuniu_walk_base` (policy id `7a759462`), files `niuniu_walk_base.json` and
`niuniu_walk_base_vectors.json`. How to train, export and embed another one: [docs/05-training.md](../../docs/05-training.md) (Chinese).

## Files

| file | content |
|---|---|
| `<name>.json` | weights, observation normalisation, clip values, clock constants, policy id |
| `<name>_vectors.json` | test vectors: `pairs` (obs -> action), `clock` (commands -> phase), `closed_loop` (one record of the nominal robot) |
| `export.py` | writes both files from a training checkpoint |
| `check_vectors.py` | reference implementation and self-test: `.venv/bin/python -I sim/onboard/check_vectors.py sim/onboard/niuniu_walk_base` |

## Joints

Order everywhere (q, dq, previous action, action): `waist_yaw, waist_pitch, FL, FR, RL, RR`.

Signs and zeros (checked in the model): hips zero = leg straight down, **positive = foot moves backward**; `waist_pitch`
positive = front body nose down; `waist_yaw` positive = front body turned left relative to the rear body. Angles in rad,
relative to the calibrated zero. In the simulation the readings are quantised to the sensor's real resolution, 330/1024 deg = 0.0056243 rad. That is NOT the servo's register unit: position and goal registers count 0.1 deg (572.958 counts/rad, 0..3000, centre 1500; `firmware/src/em3.h`).

## Observation (29 float32, built once per 50 Hz step)

| index | entry | unit before scaling | scale |
|---|---|---|---|
| 0-2 | gyro x, y, z of the body carrying the IMU, in that body's robot-aligned axes (+X forward, +Y left, +Z up at q = 0) | rad/s | 0.25 |
| 3-5 | gravity direction in the same axes, unit vector, `(0, 0, -1)` when level | 1 | 1 |
| 6 | command vx (forward speed) | m/s | 2.0 |
| 7 | always 0 (lateral speed command, not used) | | 0 |
| 8 | command wz (yaw rate, + = left) | rad/s | 0.5 |
| 9-14 | joint angles q | rad | 1 |
| 15-20 | joint rates dq | rad/s | 0.05 |
| 21-26 | previous action | 1 | 1 |
| 27 | sin(2 pi phase) | | 1 |
| 28 | cos(2 pi phase) | | 1 |

- **gyro**: body angular velocity. The sim adds a per-episode bias (sd 0.02 rad/s) and noise (sd 0.03 rad/s); subtract the
  bias measured while standing still.
- **gravity**: in the sim this is the true orientation (plus noise sd 0.015 per component, not renormalised). On the robot
  it should come from an attitude estimate (gyro integrated, accelerometer-corrected), not the raw accelerometer, which
  carries the walking accelerations. Sign: at rest, gravity = -(accelerometer reading) / |accelerometer reading|.
- **dq**: `(q_k - q_{k-1}) / 0.02`, from two successive readings, with the constant 0.02 s (not a measured period). At the first
  step of the policy dq = 0 (q_{-1} = q_0).
- **previous action**: the network output of the previous step **after the +-5 clip** (not the joint goal). At the first
  step it is `hold_target / 0.5`, i.e. 0 for the standing hold at q = 0.
- **command**: vx and wz of the robot's heading (the heading is the mean of the front and rear body directions, i.e. the
  cross's yaw). Ranges trained, see "Commands".

## Network

`obs_norm = clip((obs - obs_mean) / obs_std, -8, 8)` (elementwise, `obs_std` already includes the 1e-8; just divide), then

```
h1 = ELU(W0 @ obs_norm + b0)    W0: 128 x 29
h2 = ELU(W1 @ h1 + b1)          W1: 128 x 128
a  = W2 @ h2 + b2               W2: 6 x 128     (no activation)
ELU(x) = x if x > 0 else exp(x) - 1
```

Weights are stored row-major as `out x in` (`layers[i].W[row][col]`), float32 written with 9 significant digits (exact round
trip). The policy is deterministic (the mean; no sampling).

**Policy id**: first 8 hex digits of sha256 over the little-endian float32 bytes of `obs_mean, obs_std, W0, b0, W1, b1, W2, b2`
in that order (W row-major). A C generator can recompute it from the arrays it emits.

## Action -> joint goals

```
a_c    = clip(a, -5, 5)                 # also what becomes "previous action" next step
target = clip(0.5 * a_c, -LIM, +LIM)    # rad, same zero and sign as q
LIM    = [0.6, 0.6, 1.3, 1.3, 1.3, 1.3] # waist_yaw, waist_pitch, FL, FR, RL, RR
goal_count = zero_count + sign * target * 572.958      # register counts of 0.1 deg
```

Servo gains as trained: P 8000, D 600 (model: kp 0.68 N*m/rad, torque limit 0.20 N*m). Timing assumed in training: see the
section at the end.

## Clock

`phase` in [0, 1), starts at **0 when the policy takes over**; it is never reset by command changes. Per 50 Hz step k:

```
obs[27] = sin(2 pi phase_k);  obs[28] = cos(2 pi phase_k)
... run the network, send goals ...
phase_{k+1} = (phase_k + hz(vx_k, wz_k) * 0.02) mod 1       # the command of step k, the one in obs_k
```

`hz(vx, wz)` with the trained constants (also in `<name>.json` -> `clock.G`):

```
B    = 0.15          # m, half track used to split the command into the two sides
L    = 0.110         # m, leg length of the training model (clock.leg_length); the real leg is 83 mm, keep 0.110 for this policy
AMIN = 0.20943951    # rad (12 deg), stride amplitude at slow speed
AMAX = 0.59341195    # rad (34 deg), stride amplitude at VMAX
VMAX = 0.18          # m/s
TSW  = 0.37          # s, swing time
HZ_STILL = 0.6       # Hz

sp = max(|vx - wz*B|, |vx + wz*B|)
if sp <= 0.02:  hz = HZ_STILL
else:
    A  = AMIN + (AMAX - AMIN) * clip(sp / VMAX, 0, 1)
    hz = 1 / (2 * L * sin(A) / sp + TSW)
```

Examples: vx 0.04 -> 0.508 Hz, 0.08 -> 0.719, 0.12 -> 0.838, 0.18 -> 0.949; in-place wz 0.4 (sp 0.06) -> 0.631 Hz.

**At zero command** the clock keeps running at 0.6 Hz; the policy stands still because the command is zero (it was trained
to stand at q near 0 there, with the clock running). Do not stop or reset the clock when the command returns to zero.

## Commands

Trained distribution, resampled every 4 s (steps, no ramps): vx uniform 0..0.18 m/s, 15 % of draws backward -0.08..-0.03;
wz 0 in half the draws, else uniform -0.5..+0.5 rad/s; 10 % turn in place (vx 0, |wz| 0.25..0.5); 20 % stand (0, 0).
What works in the sim (`sim/results/stats_*.md`): forward 0.04..0.16 m/s, turning while walking up to about
+-0.23 rad/s at vx 0.08. In-place turning reaches only about 0.13 rad/s and backward is a shuffle: do not rely on either.
The firmware clamps commands to vx -0.06..0.25 and |wz| <= 0.4. Above 0.18 the policy is outside its training range: in the sim
0.22 reaches 0.147 m/s and 0.25 reaches 0.155 m/s without falls (256 robots, 10 s), and 0.30 gains nothing more.

## Fall / stop

Training ended an episode when the gravity z component rose above -0.5 (tilt > 60 deg) or the cross was below 60 mm. The
policy has never seen anything beyond that; the firmware should stop (hold or torque off) there.

## Test vectors (`<name>_vectors.json`)

- `pairs`: about 300 raw observations from randomised rollouts (shoves, noise, several commands) and the raw network output
  (before the clip). Tolerance: |da| < 1e-4 (float32, different summation order).
- `clock`: 560 steps, phase starting at 0, commands stepping through stand, slow, fast, turns both ways, backward, stand.
  Columns `cmd_vx, cmd_wz, phase, sin, cos, hz`; `phase` is the value used in that step's observation.
- `closed_loop`: 700 steps of the nominal robot (no randomisation, no noise): 1 s standing hold at q = 0 with zero command,
  4 s at vx 0.06, 3 s at 0.14, 3 s turning (0.08, +0.4), 3 s zero command. Per step the inputs `gyro, gravity, q, cmd` and the
  expected `phase, obs, action, target`. Rebuild obs from the inputs with your own previous q, previous action and clock,
  starting from the standing hold (previous action 0, dq 0, phase 0). `check_vectors.py` does exactly this.

## Timing and robot differences the training assumed (`niuniu_walk_base`)

- **Leg length**: the training model had 110 mm legs with a 12 mm foot ball (228 g in all); the robot has 83 mm legs with an 8 mm ball
  (220 g). On the corrected model the policy does not fall and reaches 60-76 % of the commanded forward speed.
- **IMU** on `base` (the cross), site at (26.6, 0, 0) mm in the cross frame, axes robot-aligned at q = 0. The firmware rotates
  the chip's readings into these axes with the stored mount calibration; the training randomised the remaining mount error by
  up to +-3 deg about each axis (per robot).
- **Latency**: a new goal takes effect 10-30 ms after the observation's readings (uniform in 2 ms steps, per episode; nominal
  robot 22 ms = one 20 ms cycle plus the bus). The firmware must keep reading -> goal acting at or below 30 ms; everything
  beyond was never seen. The servo's own response is the fitted position loop (kp 0.68 N*m/rad, 0.20 N*m, about 6 rad/s free).
- **Joint zeros**: up to +-2 deg off per joint (per episode): the policy reads `true + error` and the servo holds the reading.
- **Start**: 30 % of the training episodes started from the standing hold the firmware uses (all joints at reading 0,
  previous action 0, dq 0, phase 0, zero command for 0.5-3 s, then a command step). 20 % of the commands are (0, 0).
- **Loop**: always 50 Hz; dq uses the constant 0.02 s. A missed tick is not something the policy has seen.
- Not modelled at all: the servo dead zone, gear play, structural elasticity (legs, waist, horns). Masses are from CAD and
  a mass table, not weighed (randomised +-15 % per body).
