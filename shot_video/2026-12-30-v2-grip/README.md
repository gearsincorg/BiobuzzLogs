# V2 shooter with grip added at the ball exit, one 4-ball volley, 2026-12-30

Clip IMG_6913.MOV (512 frames, 240 fps slowed to 30; not in this repo).
Log: ShooterCalibrationOpMode_20261230-160402, volley at 83.65 s. Target 16.0 m/s, 70 in from the red hive, hood fixed at 65 deg.
Compare with `../2026-12-30-v2` (same setting, before the grip).

**Ball speed is about 38% of wheel speed (34% before, V1 about 44%): about 15% faster.** Three balls went over the hive, one in.
Launch angle 50-61 deg (54-61 before).

- Same method as the first clip: robot taken 5 in nearer the camera than the logged pose. The logged pose with gravity left free gives speeds 5-7% higher
  in both clips; the gain is 15-17% whichever way it is fitted.
- Ball 2 left 0.06 s after ball 1, so its wheel speed is uncertain (about 0.5 m/s).
- LED changes in the video and the log agree (about 211 frames against 0.88 s).
- Estimates from this: 14.5-15 m/s for 70 in, 16.5-17.5 m/s for 96 in.

![Tracked balls](ball_tracks.png)

Dotted lines: the ball positions found in the video, one color per tracked piece (a ball can have more than one).
