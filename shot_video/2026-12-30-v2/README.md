# V2 shooter (72 mm, 1:1), one 4-ball volley filmed 2026-12-30

Clip IMG_6912.MOV (374 frames, a slowed-down 30 fps export of 240 fps; not in this repo).
Log: ShooterCalibrationOpMode_20261230-154211, volley at 29.7 s. Target 16.0 m/s, hood commanded 78 deg from horizontal.

**The ball leaves at about 34% of wheel speed (32-35%); V1 on 2026-12-29 was about 44%.** Both 20 in above the floor.
The hood was fixed at 65 deg (Mr Phil; the logged 78 is only what the software asked for). Launch angle averages 58 deg,
7 deg flatter than the hood, the same as V1.

The shot was meant for the RED hive, 70 in away (the logged distance), aimed by hand. The balls flew into the BLUE hive,
about 50 in away, which was in the way: they were short for red (an estimated 5 in low at its lip).

How far to trust it
- Frame rate: the LED went from green to blue to red 0.90 s apart in video at 240 fps, 0.88 s in the log.
- Scale: with gravity left free the fit gives 389-412 (true 386); the lower value, with the robot 5 in nearer the
  camera than the logged pose, is used in balls.csv. The logged pose gives ball speeds about 5% higher (33-37%).
- Wheel speed at each ball is matched to the log by the LED, about 0.1 s uncertain: balls 3 and 4 could be off by 0.5 m/s.
- One volley, one speed, one hood setting.

`scripts/` is a record of the one-off steps (paths typed in); the maths is tools/shotvideo.py's.

![Tracked balls](ball_tracks.png)

Dotted lines: the ball positions found in the video, one color per tracked piece (a ball can have more than one).
