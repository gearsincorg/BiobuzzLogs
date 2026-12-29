# Slow-motion shot analysis, 2026-12-29

Can the hood angle make up for a sagging flywheel? Two teleop volleys (4 balls each) were filmed at
240 fps and matched to their shooter logs.

**Answer: not at this distance.** The shot has almost no height to spare even at full RPM. The fix is
more flywheel speed, or letting the flywheel recover between balls.

Setup: robot standing still, 70 in from the goal, shooting from the side; hood 23.1 deg from vertical;
target 4648 RPM (flywheel 13 in above the floor, lower lip of the hive opening 53 in).
Logs: [volley 1](../../web/GFORCE_Teleop_20261229-150720.html), [volley 2](../../web/GFORCE_Teleop_20261229-150858.html).

## Results

| Volley / ball | RPM as it left | Speed (in/s) | Exit angle from vertical | Peak height | Result |
|---|---|---|---|---|---|
| 1 / 1 | 4570 | 215 | 29 deg | 62 in | in the hive* |
| 1 / 2 | 4650 | 203 | 30 deg | 57 in | in the hive* |
| 1 / 3 | 4560 | 209 | **23 deg** | 63 in | **missed: too steep, fell short** |
| 1 / 4 | **4310** | **193** | 33 deg | 52 in | **missed: passed under the hive** |
| 2 / 1 | 4590 | 207 | 30 deg | 58 in | in |
| 2 / 2 | 4570 | 205 | 27 deg | 59 in | in |
| 2 / 3 | 4630 | 208 | 32 deg | 58 in | in |
| 2 / 4 | 4690 | 211 | 37 deg | 54 in | in |

\* One of these two bounced back out; the video doesn't settle which.
Speed and angle are taken 20 in above the floor.

![Flywheel speed](flywheel_two_volleys.png)

![Ball trajectories](ball_trajectories.png)

## Findings

- **Sag costs ball speed directly.** Volley 1 ball 4 left about 7% low on RPM and flew about 7% slower.
- **The hood could not have saved it.** At its best possible angle that ball reaches the near lip at
  about 46-47 in; it needs about 54.5 (lip plus ball radius). Each 100 RPM lost costs about 3 in there.
- **The table's hood angle is already near the best one.** Balls leave about 7 deg flatter than the hood
  setting (average 30 deg for a hood of 23.1).
- **Exit angle varies a lot at one hood setting: 23 to 37 deg.** That alone caused the ball 3 miss. The
  cause isn't known; uneven feeding or grip on the ball is worth checking.
- **Volley 2 did better because it paused.** After the first pair the flywheel fell to 4286 and was back
  near target about 0.3 s after the second ball left, so balls 3 and 4 left at full speed.
- **Closer shots (estimated, not filmed):** 45 in runs out of height about 100 RPM low, 30 in about
  100-200 RPM low.

## Suggested trial (not done yet)

Raise the RPM about 4% (`SHOT_RPM_SCALE` 1.0 to 1.04 in `ShooterSubsystem`; affects teleop and auto at
every distance) and leave the hood alone. Estimated to add about 5 in at the lip, enough for roughly
200 RPM of sag, but not for the 340 of volley 1 ball 4. Check for overshoots and bounce-outs.

## How it was done, and how far to trust it

- Camera: iPhone 14 Plus, about 20 in up. Its position was solved from the field walls, hive feet and
  flowers, which put it 82-85 in from the ball path (84 by tape).
- Each flight was fitted in 3D with gravity fixed at 386 in/s^2 and one shared air-drag value.
- Video and log were synced by the ball-count LED changing color. Video-to-log pairing is by order.
- Launch time is when the ball passed flywheel height, worked back from the first frame it was seen in.
- Heights: good to about 2-3 in. Speeds: ignoring drag instead gives values about 4% lower.
- Launch times: about 0.02 s. The RPM was falling fast for volley 1 balls 3 and 4, so those could be off
  by 100 RPM or so. The logged speed also probably lags a little, so true values may be lower.
- Only 8 balls at one distance: a good look at what happens, not statistics.

## Files

- `data/balls.csv`: the table above, unrounded. `data/tracks_px.csv`: tracked ball positions in the video.
  `data/flywheel_rpm.csv`: logged RPM around each volley.
- `scripts/`: the one-off Python scripts, kept as a record. They need the original videos
  (`IMG_6890.MOV`, `IMG_6891.MOV`; not in this repo) and the raw log CSVs, and have landmarks and paths
  for these two clips typed in.
