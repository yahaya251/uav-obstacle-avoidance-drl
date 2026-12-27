# UAV obstacle avoidance with local LiDAR observations

[Lab introduction](docs/lab-brief.md) · [How the algorithm works](docs/project-explained.md) · [Windows and Ubuntu](docs/clean-install.md) · [Qingyun-2 experiment](research/Platform/README.md) · [Changes](CHANGELOG.md)

A simulated UAV knows its goal and estimates its motion. It has no obstacle map. Can a learned policy steer around obstacles more consistently than an artificial potential field (APF), and does it still reach the goal when PX4 tracks the requests?

The main experiment uses a **Qingyun-2 model with a Livox Mid-360 approximation**. Isaac Lab evaluates a fixed-height policy. Gazebo, ROS 2 and PX4 test that policy in a separate software-in-the-loop simulation. The repository does not contain real flight logs or a hardware controller.

## See the routes

1. Download a local copy and open [Review.html](research/Platform/Fixtures/Review.html) in a browser. The HTML is self-contained. No installation is required for playback.
2. Start on the single post, select **All three controllers** and compare **Gazebo + PX4 · Run 1** with **Run 2**. Use **Top view** to see the turn, then **Inspect LiDAR** to see the input for each controller. In run 1, [open decision 43](research/Platform/Fixtures/Review.html#track=gazebo&layout=single_obstacle-50001&method=PPO&time=4.204&sector=13) to change one flag and compare both networks on an otherwise identical input.
3. Switch to **Isaac Lab** for any of 106 layouts. Try **Loop these three** to see the former stalls at 91000, 91005 and 91020. The overlay compares separate trials. Playback never commands a vehicle.
4. Open [the loss comparison](research/Platform/Fixtures/Loss.html) to compare normal and perturbed scans. **First hold** explains a remaining timeout. Open [the three-room comparison](research/Platform/Fixtures/Transfer.html) for the same starting geometry in Isaac Lab and Gazebo.

## Read the evidence

| Simulation and layout set | APF | Previous PPO (40 inputs) | Retrained PPO (76 inputs) |
| --- | ---: | ---: | ---: |
| Isaac Lab, shared layouts | 4/6 | 6/6 | 6/6 |
| Isaac Lab, standard layouts | 43/60 | 60/60 | 60/60 |
| Isaac Lab, varied layouts | 0/40 | 40/40 | 40/40 |
| Gazebo and PX4, run 1 | 4/6 | 6/6 | 6/6 |
| Gazebo and PX4, run 2 | 4/6 | 6/6 | 6/6 |
| Gazebo and PX4, additional three starts | 0/3 | 3/3 | 3/3 |

Each cell counts arrivals over attempts. The previous Qingyun-2 policy (seed 17) reads 40 inputs. The new policy (seed 7) adds one flag per LiDAR sector. A valid return at 6 m or farther is encoded as **(1, 1)** and an unobserved direction as **(1, 0)**. A near alarm is **(0, 1)**. The 40 varied layouts all test the same obstacle family.

**Why the three stalls cleared.** With an unconditional near-obstacle hold, both policies stopped on the same three layouts. A shared scan check now allows a short step away from the obstacle when three opposite sectors confirm clearance. Both policies then reached all 106 goals. The new policy finished those three cases in 14.2, 13.9 and 14.0 s.

**What changes under partial loss.** In a 200-layout fixed-height test run in Torch and Isaac Lab, the previous and new pipelines reached 74/200 and 200/200 goals with up to six randomly removed returns per tick. APF reached 70/200 in Isaac Lab. With a persistent three-sector gap, the prior and new pipelines reached 138/200 and 197/200. APF reached 75/200. The [diagnostic results](research/Platform/README.md#missing-sector-tests) include all failures and training controls.

Across both main Gazebo runs, 36/36 flights passed the ROS 2 and PX4 integration checks and 32/36 reached the goal. The 4 navigation timeouts are included. The [startup ledger](research/Platform/Fixtures/starts.json) lists the 3 pre-navigation interruptions across the main and supplementary flights, including their separate retries.

Review the [first campaign](research/Platform/Fixtures/outcomes.csv), [second Gazebo run](research/Platform/Fixtures/replication.csv) and [evaluation conditions](research/Platform/README.md#what-the-tests-establish) together. These small repeat runs describe the same six layouts. They cannot establish field reliability.

## Run the project

For Windows 11 x64, read the [installation guide](docs/clean-install.md). The quick checks work without starting a flight.

```bat
Setup-Windows.cmd -Mode Replay
Run-Qingyun.cmd -Mode Check
Run-Qingyun.cmd -Offline
Run-Qingyun-Steps.cmd -Plan
```

| Goal | Command from the root | What opens or runs |
| --- | --- | --- |
| Review saved paths | `Run-Qingyun.cmd` | Local browser, 106 Isaac layouts and six paired Gazebo routes |
| Inspect partial LiDAR loss | `Run-Loss-Review.cmd` | Matched paths and a condition selector for all 4,200 fixed-height trials |
| Compare the three former stalls | `Run-Transfer-Review.cmd` | Recorded paths from both simulators |
| Query measurements | `Run-Qingyun.cmd -Mode Records` | Local SQLite index, private notes and links to all trajectories |
| Present all three views | `Run-Complete-Demo.cmd` | Browser and Gazebo replays plus live Isaac Lab. Use `-Run qy01` for an audited local run. |
| Choose a stage | `Run-Qingyun-Steps.cmd` | Twelve numbered actions |
| Watch live policy decisions | `Run-Qingyun-Isaac.cmd` | Continuous APF and retrained PPO comparison on a configured NVIDIA host |
| Replay Gazebo motion | `Run-Qingyun-Ubuntu.cmd` | Two desktop shortcuts and the recorded comparison in the managed Ubuntu guest |
| Collect fresh evidence | `Run-Qingyun-Full.cmd -Run qy01` | CPU reference, Isaac Lab, scan-loss checks, finite display check, 18 new PX4 SITL flights and an audit |
| Include three additional rooms | `Run-Qingyun-Full.cmd -Run qy02 -WithRegression` | All of the above evaluation steps and nine extra closed-loop flights |
| Reopen that result | `Run-Qingyun.cmd -Run qy01` | Checked local review for that run |

The normal and extended Full commands start separate studies. To add the nine flights to a completed run, use `Run-Qingyun.cmd -Mode Regression -Run qy01`. A full campaign requires a configured host and simulation guest. After an interactive campaign the new comparison stays open alongside the simulator displays. Use `-NonInteractive -Headless` for unattended collection after license acceptance. Use a new ID each time. Training is optional and uses its own fresh ID. See the [detailed workflow](research/Platform/README.md#run-a-new-comparison).

## Project map

| Directory | Purpose |
| --- | --- |
| [Platform](research/Platform) | Shared profile, airframe, sensor, guest adapter, evaluation, audit and viewer |
| [FlightStudy](research/FlightStudy) | Training, selection, SITL harness and earlier X500 controls |
| [Isaac Lab](isaac_lab) | Batched policy environments and live display |
| [CrossSim](research/CrossSim) | Common layouts, references and geometry |
| [ScanStudy](research/ScanStudy) | Separate synthetic scan errors and read-only checks of offline bags |
| [Windows host](setup/windows) and [Ubuntu guest](setup/flight-guest) | Installation and simulator support |

The following earlier experiments answer separate questions. Their sensor assumptions, vehicles and denominators differ. The X500 comparison remains available for reproducibility in [the historical results](docs/project-explained.md#what-the-published-simulation-shows).

## Planar benchmark and passive monitor

This research prototype compares proximal policy optimization (PPO), an artificial potential field (APF), and direct goal seeking on identical planar obstacle layouts. A separate software-in-the-loop (SITL) stack checks simulated LiDAR and flight-controller telemetry. The SITL monitor logs APF velocity recommendations while PX4 stays disarmed; it does not send flight commands or evaluate closed-loop avoidance.

The following guide covers the earlier planar and passive workflows. For active simulated flight use the setup guide above. [Project and run guide](docs/project-and-run-guide.md) · [Release history](CHANGELOG.md)

| What to run | Where | Start here |
| --- | --- | --- |
| Core checks and planar benchmark | Windows, macOS, or Ubuntu, Python 3.11 or 3.12 | [Planar quick start](#planar-quick-start) |
| Passive SITL | Ubuntu 24.04, either native or a Lima guest on Apple Silicon | [Ubuntu installation and verification](simulation/README.md) |
| Parallel Isaac Lab navigation research | Windows 11 or Ubuntu x86-64 with a supported NVIDIA RTX GPU | [Isaac Lab setup, evaluation and throughput](isaac_lab/README.md) |
| Fresh Windows workstation setup | Native PowerShell and separate planar and CUDA runtimes | [Windows environment setup](docs/environment-setup.md#native-windows) |
| Complete Windows validation | PowerShell 7 with the planar and RTX runtimes | [Run-Windows.cmd](setup/windows/Run-Windows.cmd) |
| Windows demonstration and results | PowerShell 7 on a supported RTX workstation | [One-click and numbered launchers](docs/project-and-run-guide.md#demonstration-launchers) |
| Ubuntu graphical SITL | Ubuntu 24.04 desktop with Gazebo and ROS 2 | [Ubuntu desktop workflow](docs/project-and-run-guide.md#3-set-up-the-ubuntu-desktop-simulation) |
| Fresh Apple Silicon Mac setup | macOS for the benchmark; Lima for the Ubuntu simulator | [Environment setup](docs/environment-setup.md) |

## Planar quick start

On Windows, install [uv](https://docs.astral.sh/uv/getting-started/installation/) and run the PowerShell 7 entry point from the repository root.

```powershell
.\setup\planar.ps1 setup
.\setup\planar.ps1 core
.\setup\planar.ps1 smoke
```

On macOS and Ubuntu, use the shell entry point below.

With Python and Git installed, run `bash setup/planar.sh full` for setup, core checks and all three profiles. For a short first pass, use `bash setup/planar.sh setup` and `bash setup/planar.sh smoke`. The equivalent manual steps follow.

Install Git and Python 3.11 or 3.12. On macOS, [Homebrew's Python 3.12 formula](https://formulae.brew.sh/formula/python@3.12) is one option; on Ubuntu 24.04 install `git`, `python3`, `python3-pip`, and `python3-venv`. These commands run from a repository checkout. Use a fresh output directory for each run.

```bash
git clone https://github.com/yahaya251/uav-obstacle-avoidance-drl.git
cd uav-obstacle-avoidance-drl
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -e .
python -m uav_nav.checks --output runs/core-checks
```

The core checks run the navigation and passive-monitor contract tests and four deterministic planar scenarios. They require no training dependency. On Linux x86-64, install the PyTorch CPU wheel before installing the benchmark extras; on macOS and Linux ARM64, use the appropriate wheel from the package index.

```bash
# Linux x86-64 only:
python -m pip install torch==2.6.0 --index-url https://download.pytorch.org/whl/cpu
```

```bash
python -m pip install -e '.[benchmark,plots]'
python -m uav_nav.benchmark run --profile smoke --output runs/smoke
python -m uav_nav.benchmark verify runs/smoke
python -m uav_nav.benchmark plot runs/smoke
```

The benchmark pins NumPy 1.26.4, Gymnasium 1.0.0, Stable-Baselines3 2.5.0, and PyTorch 2.6.0. Plotting uses Matplotlib `>=3.8,<4`. See [environment setup](docs/environment-setup.md) for the shell shortcuts and simulator versions.

| Profile | Training steps per PPO seed | PPO seeds | Held-out layouts | Test episodes |
| --- | ---: | ---: | ---: | ---: |
| `smoke` | 1,024 | 1 | 5 | 15 |
| `exploratory` | 32,768 | 3 | 60 | 300 |
| `confirmation` | 300,032 | 3 | 60 | 300 |

```bash
python -m uav_nav.benchmark run --profile exploratory --output runs/exploratory
python -m uav_nav.benchmark verify runs/exploratory
python -m uav_nav.benchmark plot runs/exploratory

python -m uav_nav.benchmark run --profile confirmation --output runs/confirmation
python -m uav_nav.benchmark verify runs/confirmation
python -m uav_nav.benchmark plot runs/confirmation
```

Each profile selects PPO checkpoints on validation layouts before evaluating the test set. The profiles differ in training budget and may use different test layouts, so compare controllers within a profile. The archived confirmation benchmark recorded 48 of 60 successes for APF, 24 for direct goal seeking, and 45, 47, and 42 for the three PPO seeds. All five controller configurations timed out on the 12 U-shaped layouts. See the [system design](docs/design.md) for the test definitions and limits of these results.

## Repository map

| Path | Purpose |
| --- | --- |
| `src/uav_nav/core.py` | Shared observation builder, APF, and action limiting |
| `src/uav_nav/kinematics.py` | Seeded planar worlds, simulated sensor, and kinematic environment |
| `src/uav_nav/benchmark/` | PPO training, paired evaluation, independent verification, and plots |
| `tests/` | Navigation and passive-monitor contract tests |
| `simulation/` | Ubuntu SITL launcher, sensor bridge, passive monitor, and dashboard |
| `setup/` | Planar runner, Ubuntu bootstrap, one-command SITL capture, pinned versions, and Lima configuration |
| `isaac_lab/` | Optional Isaac Sim scene, vectorized sensing and motion, PPO, paired evaluation, and throughput checks |
| `examples/reference_metrics.json` | Archived benchmark configuration and aggregate results |

| Run output | What it records |
| --- | --- |
| `run_manifest.json`, `frozen_splits.json` | Runtime and dependency versions, algorithm settings, source hashes, and exact layouts |
| `ppo_seed_*/validation_scores.json`, `ppo_seed_*/best_validation.zip` | Validation scores and selected checkpoint for each PPO seed |
| `summary.json`, `test_episode_results.csv` | Aggregate results and one row per held-out episode |
| `test_trajectories.csv.gz` | Stepwise positions, executed actions, and constraint reasons |
| `independent_verification.json` and plot files | Independent audit and visualization of the benchmark records |
