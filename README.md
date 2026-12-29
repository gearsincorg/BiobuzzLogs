# BIOBUZZ logs

Robot logs and test data for the BIOBUZZ robot, kept apart from the code repo
(gearsincorg/FtcRobotController). Clone this next to it, as `C:\GitHub\BiobuzzLogs`
beside `C:\GitHub\FtcRobotController` (or set `BIOBUZZ_LOGS` to where it is).
The tools in `FtcRobotController/tools` read and write here.

Raw data and generated pages are kept apart: data in `logs/` (and the other data folders), generated HTML in `web/`.

| Folder | Written by | Committed |
| --- | --- | --- |
| `logs/` | `shotlog.py`: raw shooter log CSVs, loop summaries; raw hub dumps | no (local), except odd files already committed |
| `logs/events/` | `shotlog.py`: auto event logs | yes |
| `web/` | `shotlog.py`: one generated page per shooter log, `index.html` | yes (this is what Pages shows) |
| `shot_scores/` | `shotscore.py`: practice hit / miss CSVs | yes |
| `turret_runs/` | `turretlink.py` | `journal.md` only |
| `brake_runs/` | `brakepower.py` | no (local) |
| `shotcal_archive/` | by hand: shot table records | yes |
| `shot_video/` | by hand: slow-motion video analyses (charts, data, notes; not the videos) | yes |

Online: https://gearsincorg.github.io/BiobuzzLogs/ (GitHub Pages, branch `main`, root).
