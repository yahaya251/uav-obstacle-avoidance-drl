# Qingyun-2 navigation with a Mid-360 model

[Project overview](../../README.md) · [Lab introduction](../../docs/lab-brief.md) · [Installation](../../docs/clean-install.md) · [Simulation profile](qingyun2.json)

The navigation question is whether a controller can make a detour and then reach the goal using local returns and estimated motion. A fixed-height Isaac Lab evaluation tests decisions. A second experiment in Gazebo measures what the simulated vehicle does when PX4 tracks those decisions. All results here come from simulation.

## Review a flight first

Open [Review.html](Fixtures/Review.html) from a local checkout or run `Run-Qingyun.cmd`. The page works offline and connects to no vehicle. It opens on the single post. Select **All three controllers**. Pause, drag the timeline, and switch to **Top view**. Select **Inspect LiDAR** on a Gazebo track to see its own sector readings. Compare the final gap at the same navigation time, then inspect each endpoint. One aircraft stopping on screen while another continues means that its recorded segment ended. The aircraft flew separately.

Two Gazebo runs share a layout list. Choose the second run to check whether a result repeats. The Isaac Lab option shows the common paired trajectories. Its distance panel shows progress toward the goal. The other 100 Isaac layouts per method are included in the records. The six scene buttons advance in order and wrap.

| Purpose | Entry | Scope |
| --- | --- | --- |
| Run 1 | [outcomes.csv](Fixtures/outcomes.csv) | 318 Isaac Lab rows and 18 Gazebo rows |
| Run 2 | [replication.csv](Fixtures/replication.csv) | 18 new Gazebo rows with ULog hashes, including all failures |
| Goal checks | [proximity.csv](Fixtures/proximity.csv) | Closest pose sample, closest estimate tick and time-matched measured distance for all 36 flights |
| Selection | [winner.json](Fixtures/winner.json) | Seed scores, profile, actor, training and protocol identities |
| Actor | [actor_v2.json](Fixtures/actor_v2.json) | Portable inference weights for seed 17 |
| Prior actor | [prior selection](../FlightStudy/Fixtures/winner.json) | Frozen policy from the earlier experiment, tested here on the new profile |

## From the hardware information to the model

The vehicle values follow the air-ground system description V1.0, p. 3 and the airframe hardware guide, sections 3.1 to 3.6. Sensor settings follow the supplied upward-facing mapping and relocalization launch configurations. The generic SO(3) example has a 0.98 kg mass and different arm dimensions, so the vehicle-specific guide takes precedence. The repository contains the derived parameters and our simulator implementation. It omits the private hardware bundle.

| Quantity | Input from the platform or manufacturer | How the simulation uses it |
| --- | --- | --- |
| Frame | 360 mm wheelbase. Overall size 480 × 480 × 315 mm | Treat the wheelbase as a motor diagonal. Put the hubs at ±0.12728 m on each horizontal axis. Body FLU coordinates convert to PX4 FRD by changing the lateral sign for the motor allocation. |
| Mass | 2.13–2.36 kg with battery. 3 kg maximum takeoff mass. 0.6 kg maximum additional load | Use the midpoint 2.245 kg including battery and four 0.016 kg rotor proxies. The payload ceiling is not an installed mass. |
| Inertia and propulsion | No measured inertia tensor, thrust curve or motor response in the supplied data | Uniform body approximation, disc rotors with 0.102 m radius, PX4 SITL motor plugins. Calibration is outstanding. |
| Energy | 6S, 22.2 V nominal, 5,300 mAh, 10–13 min quoted flight time | Simulated 690 s drain setting. Audit cell count, capacity, voltage and telemetry gaps. No endurance estimate follows from short flights. |
| Speed and space | Configured speed limit 5 m/s | Bound the navigation request to 1 m/s, with a 1 m/s² nominal acceleration limit. Emergency holds and projections can override the ramp. Room width 12 m, four collision walls 9.5 m tall, post height 2.5 m. |
| Horizontal geometry | Half diagonal of the overall footprint | Disk radius 0.33941 m. Center limit ±5.66059 m on each axis. Hold threshold 0.68941 m including the 0.35 m margin. The goal radius is separately 0.35 m. |
| Flight height | Research condition | Reference 1.5 m above the resting center. The modeled center starts 0.1575 m above ground. Isaac Lab uses a fixed height. Gazebo can deviate. |

### Sensor frames and clocks

The [Livox Mid-360 specifications](https://www.livoxtech.com/mid-360/specs) give 360° azimuth, −7° to +52° elevation, 200,000 first returns per second and a typical frame rate of 10 Hz. Range depends on reflectivity. The model uses the 40 m limit at 10% reflectivity and retains 70 m at 80% for reference. The 0.1 m physical detection limit does not imply precision close to the sensor.

1. The supplied mapping launchers choose `twd:=up`. The driver settings publish at 20 Hz and apply roll 0°, pitch −30° and yaw 180° in `mid360_up.json`. Apply `Rz Ry Rx` once. Driver translation is zero. The unresolved mechanical placement is modeled at (0, 0, 0.112) m in the body frame.
2. Point-LIO lists a 0.4 m blind threshold, four lines, a 0.1 s LiDAR interval and a 0.005 s IMU interval. Its translation (−0.011, −0.02329, 0.04412) m relates the LiDAR and IMU. It is not a measured lever arm to the aircraft center. The mapping cutoff of 100 m does not extend sensor range. Point-LIO is not running in this comparison.
3. [mid360.cc](mid360.cc) samples 500 × 20 directions every 50 ms. Alternate frames shift by half a column. Rays intersect the registered floor, walls and cylinders. A hit produces a point. The 10,000 samples per frame are a ray budget. Occlusion, tilt and range can reduce the number of returns. This analytical model has no calibrated reflectance, noise, motion distortion or proprietary beam pattern.
4. A Gazebo Transport reader receives packed XYZ on `/wia/mid360/points`. The plugin uses the simulated pose to form body-relative displacements in east, north, up (ENU) axes. This is privileged simulation geometry. The tracker uses PX4 estimates for goal and velocity. Gazebo truth scores the trajectory. The controller never receives the obstacle list.
5. At each 100 ms decision, [sensor_link.py](sensor_link.py) rejects stale, repeated, nonfinite or wholly empty frames. [platform_model.py](platform_model.py) keeps hits within ±0.85 m of the body center. Points inside 0.4 m but above the physical minimum produce a stop signal. The closest horizontal return in each 10° sector is clipped to 6 m. The unrevised actor interface encodes missing sectors at this same limit. Logs keep the missing indices, and the viewer marks missing samples separately. A missing return cannot establish clearance.
6. [mid360_torch.py](mid360_torch.py) evaluates the even exposure at each decision in the level fixed-height model. [cpu.py](cpu.py) computes an independent NumPy reference. A timing shift or body rotation in Gazebo can change the sector input even when the layouts agree.

## How the controller learns

- The state is 36 normalized sector minima, two goal offsets scaled by 12 m and two horizontal velocity components. The actor has two 128-unit hidden layers. Its two output components request horizontal movement. It receives neither a map nor a layout ID.
- The APF baseline adds unit attraction to a repulsive term from each observed direction. With gap `g = max(0.05, distance − radius)`, repulsion is `clip(0.06 × (1/g − 1/1.5) / g², 0, 3)`. The resulting vector is bounded. Local forces can cancel or point toward a dead end.
- The [teacher](../FlightStudy/Policy/train.py) can see training geometry. It supplies detours and returns to the goal. Training pools use 0–199 and 20000–20099. Four initial states (20011, 20045, 20090, 20099) already triggered the stop rule. They stayed in the record with zero teacher rows. The other 296 routes yielded 48,514 initial labels before subsequent learner-state relabeling.
- [Training](../../isaac_lab/escape_train.py) starts with behavior cloning and four rounds of correction on non-recess layouts. PPO then runs 37 rollouts of 64 environments × 128 steps, or 303,104 transitions per seed. Each rollout includes 16 supervised anchor updates to retain the demonstrated behavior. This is a combined training method. The study cannot isolate PPO's contribution.
- Validation uses 20 layouts from 10000 and 40 variations from 12000. Seeds 7, 17 and 27 reach 57, 58 and 57 goals respectively. Seed 17 wins on total arrivals. All evaluation episodes use fixed weights. Three training seeds and one selected policy cannot characterize training variance.
- On the guest, all three methods share the same stop rule and approach filter. The filter limits closing velocity along each sector with a 1.4 s horizon and 0.75941 m buffer. It projects the position lead too. The ROS 2 controller publishes references to PX4 SITL. The simulator returns new observations after the aircraft responds. PX4 remains responsible for low-level tracking.

## What the tests establish

[Run 1](Fixtures/outcomes.csv) used `qytrain02/evaluate01`, `qy20261227/flight01` and `qytrain02/flight02`. [Run 2](Fixtures/replication.csv) used `qyrepeat01/isaac`, `qyrepeat01-prior/baseline` and `qyrepeat01/retrained` through the Windows Full command. The second run uses the same actors and fresh closed-loop flights. The 318 Isaac episode summaries and 18 paired trajectories matched across the two passes. Count those Isaac cases once.

| Test | APF | Prior PPO | Retrained PPO |
| --- | ---: | ---: | ---: |
| Isaac Lab, paired | 4/6 | 5/6 | 6/6 |
| Isaac Lab, standard | 43/60 | 50/60 | 60/60 |
| Isaac Lab, varied | 0/40 | 32/40 | 37/40 |
| Gazebo, run 1 | 4/6 | 4/6 | 6/6 |
| Gazebo, run 2 | 4/6 | 3/6 | 6/6 |

The six shared layout IDs are 50000 (open), 50001 (single post), 50003 (corridor), 50012 (staggered), 50004 and 50009 (two recesses). The 60 standard layouts use 90000–90059. The 40 varied layouts use 91000–91039 and are all recess variants. Neither split is a random sample of natural environments. Layouts repeat across Gazebo runs.

The flight integration checks passed for all 36 PX4 simulations. There were 9 timeouts and no recorded obstacle contacts. The prior actor timed out on the single-post and corridor routes in run 2 after reaching both goals in run 1. On the first recess route it did the reverse.

On the 50 standard Isaac layouts where both actors arrived, the mean reduction in navigation time was 1.902 s. Ten additional prior-actor timeouts remain in the success counts. On 91000, 91005 and 91020, the retrained actor stayed at the initial position for all 240 ticks because the footprint enlarged the hold region. The score measures the combined sensing, policy and guard behavior.

The first Gazebo capture contained 2,814 decisions. There were 25,650 missing sector observations among 101,304, or 25.32%. Replay checks use saved frames every 40 decisions and independent range reconstruction. They do not certify unsampled points. A complete log, a successful arrival, a positive clearance estimate and the absence of a registered contact are different observations. A timeout is a failure to arrive, even with clean telemetry.

### Why an estimate inside the goal can still time out

On run 2, single post 50001, the prior actor's estimated horizontal gap was 0.3471 m at 13.500 s. At that same tick the Gazebo pose gave 0.3974 m. The smallest recorded Gazebo gap over the whole navigation segment was 0.3687 m at 12.060 s. It missed the goal radius by about 1.9 cm. No guard tick occurred. A position estimate guides the controller. The simulated pose and clock determine the score. This discrepancy alone does not identify the cause of the timeout.

[proximity.py](proximity.py) reads the full-rate pose file and the decision records after the primary audit. It matches timestamps before comparing distances. A last decision and the terminal pose can occur at different instants. The decimated viewer should not be used to reconstruct sub-tick scoring.

## Run a new comparison

See [clean installation](../../docs/clean-install.md) for host tools, license handling and Ubuntu guest provisioning. Use the named Qingyun launchers for every new command. A dry run only displays the menu. In a new checkout on Windows, use Command Prompt at the project root.

```bat
Run-Qingyun-Full.cmd -Plan
Run-Qingyun.cmd -Mode Check
Run-Qingyun.cmd -Mode Environment
Run-Qingyun-Full.cmd -Run qy01
```

**Full** runs the offline checks, environment checks, CPU paths, Isaac Lab evaluation, a finite headless display check, 18 closed-loop Gazebo flights and the raw-data audit. It uses the published weights. After a successful interactive audit it opens the checked page, a live Isaac Lab comparison with the selected actor and an Ubuntu replay of that campaign. Existing windows stay open. Use `Run-Complete-Demo.cmd -Run qy01` later to present the same records, or omit `-Run` to show the released examples. `Run-Qingyun-Isaac.cmd` starts the live comparison on its own. Press Space in the Kit viewport to pause or resume. The graphical loop uses a separate Kit data directory. A second request reuses the active display for the same actor and vehicle. Optional `-Headless -NonInteractive` suppresses viewers and prompts and requires prior license acceptance for that session. Use a fresh run name. Recording over an existing campaign is refused.

For a staged run, choose `Run-Qingyun-Steps.cmd -Run qy02`. Alternatively issue the commands below individually. To train all three seeds, begin with `Run-Qingyun.cmd -Mode Train -Run qy02` before creating any other output for that ID. Skip training to use the released actor.

```bat
Run-Qingyun.cmd -Mode CPU -Run qy02
Run-Qingyun.cmd -Mode Isaac -Run qy02
Run-Qingyun.cmd -Mode Demo -Run qy02 -Headless
Run-Qingyun.cmd -Mode Gazebo -Run qy02
Run-Qingyun.cmd -Mode Audit -Run qy02
```

| Menu | Meaning | Required installation |
| --- | --- | --- |
| 01 Replay | Open the offline comparison | Local browser |
| 02 Check | Profile tests and published evidence check | Host Python with flight dependencies |
| 03 Environment | Check imports, GPU visibility and guest configuration | Host, Kit, configured guest |
| 04 CPU | Compute 18 paired reference paths | Host Python |
| 05 Isaac | Evaluate all 318 episodes | Kit and a supported NVIDIA GPU |
| 06 Demo | Show six pairs in a loop or check them headlessly | Kit and a supported NVIDIA GPU |
| 07 Gazebo | Collect 12 APF and prior-policy flights, then six new-policy flights | Running managed Ubuntu guest |
| 08 Audit | Check inputs, ULogs, clouds, commands, trajectories and outcomes. Build the HTML and CSV | Completed 04, 05 and 07 for one run |
| 09 Train | Optional training and actor selection | New run ID, Kit and GPU |
| 10 Full | Automated evaluation with published weights | Unused run ID, host and guest |

Outputs are under `research/FlightStudy/Runs/<name>` and `<name>-prior`. Open `review/Review.html` for that run. Repeat Audit on the same ID to check the stored result. The standalone viewer has no control channel. `Run-Qingyun-Ubuntu.cmd` installs the **Qingyun-2 Simulation** shortcuts and starts a recording of run 1 in a separate Gazebo world. The Ubuntu desktop actions **01 Check records** and **02 Play six Gazebo scenes** are display-only. Use `-NonInteractive` to install without playing. Start the display after acquisition to avoid competing for guest resources.

## Query a flight without changing the experiment

To install the guest playback for a new audited study, run `Run-Qingyun-Ubuntu.cmd -Run qy02`. The guest receives the APF and retrained PPO paths. The browser also includes the frozen policy. For one fresh excluded diagnostic use `Run-Live-Flight.cmd -Run extra01 -Case staggered-50012+PPO`. The checked output is `single/diagnostic.json` in that run folder.

Run `Run-Qingyun.cmd -Mode Records` for the release or append `-Run qy02` to inspect your audited run. The release index contains 354 measurements, with 318 common Isaac summaries and 36 distinct Gazebo flights. The installer uses Python with Tk on the host. Headless verification uses an in-memory SQLite database.

1. Set **Experiment** to **Gazebo run 2**, **Method** to **PPO-frozen**, and **Layout or seed** to **50001**. Choose **Query**. Compare the outcome with run 1.
2. Select a row and choose **Replay selection**. For a paired case the browser opens on that layout and run, with all three controllers. The other Isaac records contain numeric summaries.
3. Type a private observation, choose **Save note**, revise it and save again. **Delete note** removes that note after confirmation. A revision number prevents a second editor from overwriting an unseen change. Database triggers protect the measurement table from in-app updates and deletes.
4. Local notes live under `research/FlightStudy/Review` in a separate index for each review digest. Neither the database nor the notes are tracked. The replay page and CSV remain unchanged.

## Reproduce the evidence checks

Run these commands inside a Python 3.11 or 3.12 environment from the repository root. The first line can download dependencies. For browser playback alone, open the HTML file directly.

```sh
python -m pip install -e ".[flight]"
python -B -I research/Platform/test_platform.py
python -B -I research/Platform/render.py --check
python -B -I research/Platform/proximity.py --check
python -B -m unittest discover -s tests -p "test_platform_release.py"
```

The portable checks verify the release files. They cannot regenerate a private ULog. For a fresh run, Audit reconstructs evidence from its own logs using [study.py](study.py) and [validate_platform.py](validate_platform.py). To combine two audited campaigns with identical actors, matching Isaac records and distinct ULogs, use `render.py --data FIRST/comparison.json --repeat SECOND/comparison.json --output NEW_DIRECTORY` and then repeat the command with `--check`. If training produced a different actor, pass `--study FIRST` and compare only matching actors. Keep changed models in separate campaigns.

## Limits before any hardware work

The supplied onboard description lists an Orin NX 16 GB, Ubuntu 22.04, ROS 2 Humble, PX4 1.14.3 and MAVROS. The emulated test guest used Ubuntu 24.04.5, ROS 2 Jazzy, PX4 1.17.0, Gazebo Sim 8.15 and XRCE-DDS. The two software interfaces require separate verification. Our scripts restrict acquisition to the local simulation guest. There is no hardware launch mode.

The next useful evidence would be an independently measured all-up mass, inertia, rotor data and body-to-LiDAR transform, followed by time-synchronized stationary point clouds and pose logs. Before considering a new observation design, quantify missing-sector patterns and timing on those logs. Field performance, dynamic obstacles, free-altitude flight, moving-platform landing and cooperative control remain untested.
