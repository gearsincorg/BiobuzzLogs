# BIOBUZZ logs

Robot logs and test data for the BIOBUZZ robot, kept apart from the code repo
(gearsincorg/FtcRobotController). Clone this next to it, as `C:\GitHub\BiobuzzLogs`
beside `C:\GitHub\FtcRobotController` (or set `BIOBUZZ_LOGS` to where it is).
The tools in `FtcRobotController/tools` read and write here.

| Folder | Written by | Committed |
| --- | --- | --- |
| `logs/` | `shotlog.py`: one page per shooter log, `index.html` | pages and index; CSVs, summaries and raw hub `.txt` dumps stay local |
| `logs/events/` | `shotlog.py`: auto event logs | yes |
| `shot_scores/` | `shotscore.py`: practice hit / miss CSVs | yes |
| `turret_runs/` | `turretlink.py` | `journal.md` only |
| `brake_runs/` | `brakepower.py` | no (local) |
| `shotcal_archive/` | by hand: shot table records | yes |

Online: https://gearsincorg.github.io/BiobuzzLogs/ (GitHub Pages, branch `main`, root).
