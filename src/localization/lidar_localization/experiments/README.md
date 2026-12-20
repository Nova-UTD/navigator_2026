# Localization experiments in CARLA

Three commands that measure how well `lidar_localization` works against CARLA's true pose. Each one
is a single command in one normal terminal on the machine (not inside a container). They start
CARLA and the `carla_interface` bridge if needed, switch town, drive the car, record, and clean up.
Only RViz (and, for `score`, the report in your browser) opens on your desktop; everything else
runs in the background with its log in the run's `logs/` folder.

## Setup (once)

```bash
echo 'alias loc="python3 ~/navigator_2026/src/localization/lidar_localization/experiments/loc.py"' >> ~/.bashrc
source ~/.bashrc
```

You also need `ROS_DOMAIN_ID` in your `~/.bashrc` (CARLA runs on port 2000 + `ROS_DOMAIN_ID`), the
`carla_interface` repo at `~/carla_interface`, and your navigator container (`navigator_2026_carla_<user>`).

## The three steps

```bash
loc build-maps Town02                       # ~15 min: drive 10 min, build both maps
loc localize Town02 --map ground_truth      # ~7 min: localize live on the perfect map
loc localize Town02 --map slam              # ~7 min: localize live on the SLAM map
loc score <ground_truth run> <slam run>     # ~1 min: report + comparison (the run paths are printed by localize)
```

| Command | What it does | Saves |
|---|---|---|
| `build-maps <Town>` | Records a drive, then builds a **ground_truth** map (CARLA's true poses: perfect) and a **slam** map (KISS-ICP + MapClosures + pose graph) from the same drive. RViz shows the car, its lidar and the map forming | `/storage/bags/loc/maps/<Town>/<date-time>/` (also `maps/<Town>/latest`) |
| `build-maps --rebuild <folder>` | Builds the maps again from that folder's recorded drive, without driving (after a code change, or if building failed) | the same folder |
| `localize <Town> --map ground_truth\|slam` | Runs the localizer live on that map (a different route: `--seed 2`) and records what it does. RViz shows everything (below) | `/storage/bags/loc/runs/<date-time>_<Town>_<map>/` |
| `score <run> [<run> ...]` | Compares the estimate with CARLA's truth and writes a report with graphs. Two runs (one per map) also get a comparison and a verdict: is the localizer or the map the problem? | `report/` in each run, `/storage/bags/loc/reports/<date-time>/`; copies in `~/localization-reports/` (opened in your browser) |
| `stop [--all]` | Stops anything left running (`--all`: CARLA and the bridge too) | |

Ctrl-C stops any command cleanly. `loc <command> --help` lists the options (`--minutes`, `--seed`,
`--speed`, `--keep-sim`, `--no-gui`).

## What RViz shows while localizing

The colours are also in RViz's Displays list.

| Colour | What |
|---|---|
| grey | the map being localized on |
| light blue | the correct (ground_truth) map, on SLAM runs: where grey and light blue differ, the SLAM map is off |
| green / yellow | the lidar placed by the TRUE pose / by the ESTIMATE: they overlap when the estimate is right |
| cyan | the chunk being built (matched against the map every ~60 m) |
| red | the map chunk the last match used |
| orange | the estimate (arrow + trail) |
| purple | KISS-ICP alone, without the map (shows its drift) |
| blue + label | the true path, and the live error above the car |

## How the test car drives

`container/driver.py` (run in the bridge container) drives the car along the lanes like a car: it
steers toward a point a few metres ahead, its turn rate changes gradually, and it slows for corners
(`container/follower.py`, tested in `test/test_experiment_follower.py`). The car's physics is off,
so it can't crash. CARLA's own autopilot doesn't work here: the bridge does the ticking, so a
synchronous traffic manager never moves the car and an asynchronous one drives into buildings.

## Reading the report

- **Scans that never arrived** should be 0%. KISS-ICP needs every scan: a gap of a few scans can
  make it diverge, and nothing after that is a fair test. If it isn't 0%, check the node's
  `input_reliability` matches the lidar publisher.
- **Error along the drive:** a sawtooth (error climbs between matches, drops at each match) is
  drift between matches. A sudden jump that never recovers is KISS-ICP losing track.
- **SLAM map quality:** each chunk of the SLAM map against CARLA's true pose where it started. A
  localizer following the map perfectly is still off by this much.

## Files

```
loc.py              the command
common.py           CARLA, the bridge, the car, recording, cleanup (runs on the host)
container/          runs inside the containers:
  check_inputs.py     town, lidar, lidar mount and true pose are live; the car moves (navigator)
  driver.py           drives the car (bridge container), with follower.py
  live_viz.py         the true path, the live error label, the correct map (navigator)
  report.py           the scorer: reports and comparisons (navigator)
rviz/               build_maps.rviz, localize.rviz: your normal config + the experiment displays
```
