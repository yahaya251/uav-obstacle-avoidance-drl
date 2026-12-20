# Scan sensitivity and offline sensor review

Use the CPU experiment to see how a scan error changes a route. Use the offline reviewer to compare two policies on the same recorded states. Neither tool connects to a vehicle or publishes commands.

## Reproduce the synthetic paths

Run all commands from the repository root in a Python 3.11 or 3.12 environment.

```sh
python -m pip install -e ".[scan]"
python research/ScanStudy/planar.py --out runs/scan-01
python research/ScanStudy/planar.py --out runs/scan-01 --check
```

Choose a new directory for each run. Use that same directory for `--check`, which recomputes and compares `planar.csv`, `planar.json` and `Paths.html` byte for byte. The CSV has one row per episode. The JSON includes coordinates, guard steps and input hashes.

Open `runs/scan-01/Paths.html` locally. Select **Single obstacle · 50001** and **+10° sector shift**, then choose **Replay**. PPO reaches the goal in 9.9 s with ideal ranges. With the shift it times out at 24 s, still 1.99 m from the goal. **Known shift corrected** reverses the injected shift and reproduces the ideal path. This checks the indexing only. It cannot estimate a sensor mounting angle.

### Synthetic CPU results

Each cell reports **arrivals / collisions / timeouts** on six familiar layouts. The 48 episodes reuse those layouts across two methods and four conditions. The PPO actor comes from `study01`, seed 27.

| Range input | APF (n = 6) | PPO (n = 6) |
| --- | --- | --- |
| Current scan | 4 / 0 / 2 | 6 / 0 / 0 |
| Previous scan, 100 ms old after the first step | 3 / 0 / 3 | 6 / 0 / 0 |
| +10° counterclockwise shift | 4 / 0 / 2 | 4 / 0 / 2 |
| Known shift reversed | 4 / 0 / 2 | 6 / 0 / 0 |

The shift moves each range one sector counterclockwise, so a return due east appears 10° north of east. The goal and velocity stay current. Both the policy and the 0.55 m stop guard see the changed scan. PPO times out on `open-50000` and `single_obstacle-50001` under the shift. APF times out in both U-traps throughout and also on `staggered-50012` with delayed ranges.

Each policy follows its own path at fixed height with 720 analytic rays, a 1 m/s speed cap and up to 240 steps of 0.1 s. Compare travel time and distance only for shared arrivals. These deterministic simulations omit flight dynamics and provide no physical validation or independent repeats.

## Review an approved ROS 2 recording

Keep recordings, completed templates and reports outside the repository or in the ignored `research/ScanStudy/records/` directory. Leave the tracked templates blank. Use an anonymous ID and only data approved for local offline analysis.

1. Place one self-contained `.db3` or `.mcap` file in the private directory. The examples use `sample.db3`. Inspect its topics first.

   ```sh
   python research/ScanStudy/review.py inventory research/ScanStudy/records/sample.db3
   ```

2. Copy [recording.json](templates/recording.json) into that directory. Set `file` relative to the copy, e.g. `sample.db3`. Fill in `recording_id` and `permission_reference`. Set `permitted_offline_use` to `true` only with permission. Choose `synthetic`, `simulation`, `uav_recording` or `ugv_proxy` for `source`. A ground vehicle remains a proxy.
3. Specify one CDR topic each for `sensor_msgs/msg/LaserScan` and `nav_msgs/msg/Odometry`. Match the scan frame, odometry parent world frame and child body frame. Confirm a shared header clock, rigid mount and axes, and a planar segment only when documented. Confirm instantaneous scans only if zero beam time is genuine.
4. Enter the goal in recording-frame metres, the angle of recording +x counterclockwise from east, and the sensor's body-frame x/y offset in metres and yaw in degrees. Positive yaw is counterclockwise. The reviewer rotates body-frame velocity and scan endpoints into east/north coordinates. Sector 0 points east and sector 9 north. Optional scan-plane height, uncertainty and target bounds can screen for vertical overlap. Overlap alone cannot establish detection.
5. Choose a fresh report directory.

   ```sh
   python research/ScanStudy/review.py review research/ScanStudy/records/recording.json --out research/ScanStudy/records/review-01
   ```

Read `frames.csv` for the first exclusion per scan and `review.json` for counts, timing and hashes. The reviewer pairs each scan with the latest available pose at or before its header time, up to 50 ms old. It requires a sweep of at most 100 ms, tilt at most 2°, full 360° coverage, at least 6 m sensor range, valid beams and all 36 sectors. It flags gaps over 150 ms separately. Header skew does not measure end-to-end latency.

Exit code 2 means no eligible pairs. For eligible pairs, the mean Euclidean distance between raw PPO and APF actions is dimensionless. It measures disagreement only and cannot predict avoidance success or clearance.

## Stationary reference checks and tests

```sh
python research/ScanStudy/reference.py research/ScanStudy/examples/synthetic-reference.csv
python -m unittest discover -s research/ScanStudy -p "test_*.py"
```

For approved stationary observations, copy [reference.csv](templates/reference.csv) privately and preserve its header. Use one independently labelled window per view and one session, setup, platform and target per file. Enter measured range and bearing only for matched hits. The [synthetic example](examples/synthetic-reference.csv) includes seven windows and two matched hits. Tests generate temporary SQLite and MCAP recordings, exercise exclusions and coordinate transforms, and check synthetic paths without field data.
