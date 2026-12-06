# Skills in simulation

Every skill the motion tracker has learned, on the current 1.42 m model (wider shoulders, the
faceted shells). The solid robot is the trained policy; the translucent blue robot is the reference
motion it follows (a human motion generated with Kimodo and retargeted to Marvin Bot). One policy
plays all 25 clips: tracker v7, warm-started from the previous tracker and trained 1,800 more
epochs on the current model, on Newton with 16,384 robots at once; every clip stays upright.
Under each clip: the hands' and feet's mean distance from where the reference puts them,
measured relative to the pelvis.

The clips are rendered with `sim/motion/render_tracking.py`; how they are made, trained and scored
is in [sim/motion/README.md](../sim/motion/README.md). This is simulation only, though in two
simulators: replayed in MuJoCo (`sim/motion/replay_mujoco.py`) with sensor noise and the motors'
torque-speed limits, every clip stays upright and the hands, feet and joints track as closely as
in Newton, where it was trained. It has not run on hardware. The weakest skills are the
arm-heavy ones (the two-hand wave, reach forward, clap, arms raise: hands 8.5–15 cm off), and the
squat and pick-up stop 5 and 6 cm short of the reference's lowest point. The arm motors are
closest to their limits in the two-hand wave (the left shoulder yaw touches the RS10P's 42 N·m
peak) and the clap (the left shoulder roll at 73% of its rated torque, RMS).

## Walking and turning

| Walk | Walk slow | Walk back |
|---|---|---|
| ![walk](media/skills/walk.webp) | ![walk slow](media/skills/walk_slow.webp) | ![walk back](media/skills/walk_back.webp) |
| hands 4.0 cm, feet 5.5 cm | hands 4.1 cm, feet 4.5 cm | hands 4.4 cm, feet 3.7 cm |

| Jog | March | Start stop |
|---|---|---|
| ![jog](media/skills/jog.webp) | ![march](media/skills/march.webp) | ![start stop](media/skills/start_stop.webp) |
| hands 3.4 cm, feet 6.3 cm | hands 4.0 cm, feet 6.3 cm | hands 3.2 cm, feet 5.5 cm |

| Carry walk | Side left | Side right |
|---|---|---|
| ![carry walk](media/skills/carry_walk.webp) | ![side left](media/skills/side_left.webp) | ![side right](media/skills/side_right.webp) |
| hands 6.5 cm, feet 5.9 cm | hands 5.4 cm, feet 5.1 cm | hands 5.6 cm, feet 4.9 cm |

| Turn left | Turn right | Turn in place |
|---|---|---|
| ![turn left](media/skills/turn_left.webp) | ![turn right](media/skills/turn_right.webp) | ![turn in place](media/skills/turn_in_place.webp) |
| hands 4.6 cm, feet 4.7 cm | hands 5.3 cm, feet 5.8 cm | hands 2.2 cm, feet 6.3 cm |

## Whole body

| Kick | Squat | Pick up |
|---|---|---|
| ![kick](media/skills/kick.webp) | ![squat](media/skills/squat.webp) | ![pick up](media/skills/pick_up.webp) |
| hands 3.3 cm, feet 4.7 cm | hands 6.2 cm, feet 6.0 cm | hands 2.2 cm, feet 3.2 cm |

| Bow | Dance sway | Idle |
|---|---|---|
| ![bow](media/skills/bow.webp) | ![dance sway](media/skills/dance_sway.webp) | ![idle](media/skills/idle.webp) |
| hands 4.2 cm, feet 3.0 cm | hands 5.9 cm, feet 4.6 cm | hands 3.1 cm, feet 4.9 cm |

| Look around |
|---|
| ![look around](media/skills/look_around.webp) |
| hands 1.6 cm, feet 2.6 cm |

## Arms and gestures

| Clap | Wave | Wave both |
|---|---|---|
| ![clap](media/skills/clap.webp) | ![wave](media/skills/wave.webp) | ![wave both](media/skills/wave_both.webp) |
| hands 9.1 cm, feet 2.7 cm | hands 6.3 cm, feet 2.3 cm | hands 15.1 cm, feet 2.8 cm |

| Point | Reach forward | Arms raise |
|---|---|---|
| ![point](media/skills/point.webp) | ![reach forward](media/skills/reach_forward.webp) | ![arms raise](media/skills/arms_raise.webp) |
| hands 4.0 cm, feet 3.1 cm | hands 8.6 cm, feet 4.5 cm | hands 9.5 cm, feet 3.1 cm |

## Lite

[Lite](design/lite.md) has no legs, so its clips keep only the upper body (waist, arms, wrists,
neck) from the same retargeted clips. Each clip's base path and column height are written as
keyframes, not taken from the hips, and kept inside the base controller's limits and the
column's 38 mm/s. Two upper bodies were generated for Lite: holding a box and handing something
over. `sim/motion/lite_clips.py` plays each clip on Lite's wheels in MuJoCo (rollers, torque
limits) with the joints' position servos. No learned policy is needed, since Lite does not
balance.

Under each clip:

- **hands:** how far the hands are from where the clip puts them;
- **wheels:** the two lightest wheels' lowest loads, as a share of a wheel's static share (both
  near 0% would mean tipping);
- **RMS:** the joint working hardest, as RMS torque against its rating.

Every clip stays on all four wheels, and no joint passes 26% of its rating except in the dance
sway. Retargeted to the wider shoulders, that clip swings the left shoulder yaw round at up to
11 rad/s for a moment, which drives the left wrist pitch servo to its peak torque and to 65% of
its rating (RMS); on the earlier model it peaked at 18%.

| Idle | Look around | Point |
|---|---|---|
| ![idle](media/skills/lite/idle.webp) | ![look around](media/skills/lite/look_around.webp) | ![point](media/skills/lite/point.webp) |
| hands 0.7 cm, wheels 94/95%, RMS 8% | hands 0.9 cm, wheels 96/97%, RMS 7% | hands 1.3 cm, wheels 84/85%, RMS 15% |

| Wave | Wave both | Clap |
|---|---|---|
| ![wave](media/skills/lite/wave.webp) | ![wave both](media/skills/lite/wave_both.webp) | ![clap](media/skills/lite/clap.webp) |
| hands 1.1 cm, wheels 79/83%, RMS 18% | hands 2.0 cm, wheels 69/75%, RMS 17% | hands 1.9 cm, wheels 58/76%, RMS 23% |

| Arms raise | Dance sway | Hand over |
|---|---|---|
| ![arms raise](media/skills/lite/arms_raise.webp) | ![dance sway](media/skills/lite/dance_sway.webp) | ![hand over](media/skills/lite/hand_over.webp) |
| hands 3.4 cm, wheels 90/94%, RMS 24% | hands 1.9 cm, wheels 12/50%, RMS 65% | hands 1.1 cm, wheels 92/95%, RMS 16% |

| Reach forward (column rises 0.10 m) | Carry (1 kg box, 1.2 m) | Turn (180°) |
|---|---|---|
| ![reach forward](media/skills/lite/reach_forward.webp) | ![carry](media/skills/lite/carry.webp) | ![turn](media/skills/lite/turn.webp) |
| hands 1.2 cm, wheels 57/67%, RMS 20% | hands 2.1 cm, wheels 76/76%, RMS 26% | hands 0.7 cm, wheels 58/90%, RMS 8% |

| Sidestep (0.6 m and back) | Wave while driving | Column rise |
|---|---|---|
| ![sidestep](media/skills/lite/sidestep.webp) | ![wave drive](media/skills/lite/wave_drive.webp) | ![rise](media/skills/lite/rise.webp) |
| hands 0.8 cm, wheels 55/82%, RMS 8% | hands 1.2 cm, wheels 67/84%, RMS 18% | hands 0.7 cm, wheels 95/96%, RMS 8% |

The dance sway is the closest to the base's limit: one wheel drops to 12% of its share as the
torso swings.

The leg clips (walking, jogging, sidesteps, the kick, the march) and the bow have nothing to map
onto. The squat and pick-up need a reach to the floor, which Lite's hands, at least 0.44 m up,
cannot make.
