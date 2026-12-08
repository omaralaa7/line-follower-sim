# Line follower simulator: bang-bang vs PD

Companion code for the Threshold Tech video *"Your Line Follower Crashes on Curves? 3 Fixes (L298N, TCRT5000, PID)"*.

![laps](laps.png)

A small differential-drive robot follows a 5.4 m taped track with one tight bend (radius ≈ 13 cm).
Run the same robot with **bang-bang** steering (line left → stop the left wheel, line right → stop the right wheel)
and with **PD** steering, at any top speed, and compare lap times and how far it swings off the line.

## Run it
```
pip install -r requirements.txt
python linefollower_sim.py
```
Output:
```
mode    speed   result  max off line
bang   0.77m/s   7.89 s         10 mm
pd     0.77m/s   9.68 s          6 mm
bang   1.43m/s   7.89 s         76 mm
pd     1.43m/s   5.07 s         16 mm
```
Doubling the top speed doesn't make bang-bang any faster (all the extra speed goes into zig-zagging), while PD laps 36 % faster.
At low speed bang-bang actually wins: smooth control pays off once you're fast.

Try your own numbers:
```
python linefollower_sim.py --speeds 0.5 1.0 1.5 --kp 1.5 --kd 0.1 --lag 0.2
```
- `--speeds` top wheel speeds in m/s · `--kp` `--kd` PD gains (error is normalised to −1…+1)
- `--lag` motor time constant in seconds (how slowly the wheels reach a new speed) · `--json` save the paths

## The model (and its limits)
- 5 IR sensors 15 mm apart, 80 mm ahead of the axle, 19 mm black tape, 200 Hz control loop, 130 mm wheelbase.
- Wheels follow the commanded speed with a first-order lag (default 0.12 s): this is what makes bang-bang overshoot.
- If no sensor sees the line, the robot keeps turning toward where it last saw it; > 0.4 s off the line = LOST.
- It's a kinematic model: no wheel slip, no battery sag, no sensor noise. Real robots are messier; use it to build intuition
  and to see why tuning works, not as a lap-time prediction for your robot.

## Tuning recipe (works on real robots too)
1. Kd = 0. Raise Kp until the robot follows the line but wobbles.
2. Raise Kd until the wobble dies.
3. Raise the speed and repeat.

MIT licence.
