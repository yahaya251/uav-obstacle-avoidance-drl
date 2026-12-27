# Release history

## 2026-12-28 · Version 0.5.0

- [Actor input controls](research/Platform/actor_input.py) replay all seven scan conditions with identical policy weights. Each command influences the next state. The motion guard keeps the actual coverage flags.

- The new 76-input policy distinguishes a missing LiDAR return from a measured distance at the 6 m cap. The previous 40-input Qingyun-2 actor remains in [Prior](research/Platform/Prior/) for matched tests. A [recorded example](research/Platform/Fixtures/Review.html#track=gazebo&layout=single_obstacle-50001&method=PPO&time=4.204&sector=13) isolates the effect of changing one flag.
- A shared near-obstacle check permits a bounded outward step only with three confirming sectors. It clears the three original stalled starts for both actors. The hard stop, goal radius and deadline stay in place.
- Added retraining with perturbed supervised inputs, seed selection, controls for flags and supervised updates, matched loss tests and [recorded paths for 4,200 trials](research/Platform/Fixtures/Loss.html). The fixed-gap test preserves all remaining timeouts.
- Repeated the two-simulator evaluation. The [nine additional Gazebo flights](research/Platform/Fixtures/Transfer.html) test the original three starts under ROS 2 and PX4. The [startup ledger](research/Platform/Fixtures/starts.json) separates zero-decision interruptions from scored attempts.
- Updated the Windows menus, live Isaac loop and Ubuntu replay. [Run a new campaign](research/Platform/README.md#run-a-new-comparison) or inspect the offline trajectories. Existing X500 studies still have separate launch paths.

## 2026-12-27 · Qingyun-2 and Mid-360 simulation

- Added the shared [hardware profile](research/Platform/qingyun2.json), a Gazebo airframe and an analytic point cloud plugin, a GPU projection and a CPU reference. The profile separates documented values from modeling assumptions.
- Retrained three policy seeds, selected on validation only and preserved the old actor as a matched comparison. The six-route recorded viewer distinguishes two Gazebo runs and the fixed-height Isaac Lab evaluation.
- Added Windows commands for offline playback, staged runs, training, live Isaac demonstrations, managed guest playback and fresh closed-loop acquisition. Legacy X500 studies remain available through explicit study options.
- Added consistency checks for the flight logs, clock, sensor projection, profile and actor. [Installation](docs/clean-install.md) and [experiment notes](research/Platform/README.md) explain how to repeat the tests.

## 2026-12-21 · Navigation guides and offline scan analysis

- Add the [short introduction](docs/lab-brief.md) and [project walkthrough](docs/project-explained.md). Distinguish the recorded flight study, live Isaac demonstration and passive monitor.
- Package a CPU experiment with 48 synthetic paths and a standalone comparison viewer. Add an optional offline ROS 2 recording reviewer, stationary reference checks, blank templates and synthetic tests.
- Keep the published policy and replay inputs unchanged. Exclude local recordings and review outputs from source control.

[Previous main](https://github.com/yahaya251/uav-obstacle-avoidance-drl/commit/df5b8c5158a4a4f38d5d878b9961dbc1ff83d0d3) · [Rollback branch](https://github.com/yahaya251/uav-obstacle-avoidance-drl/tree/rollback/pre-project-guides-20261221)

## 2026-12-17 · Clean installation and bounded Gazebo comparisons

[PR #5](https://github.com/yahaya251/uav-obstacle-avoidance-drl/pull/5) added the independent Windows and Ubuntu installation workflow, arena walls, navigation-focused playback, recovery of interrupted starts and launcher checks.

## 2026-12-16 · Portable flight study

[PR #4](https://github.com/yahaya251/uav-obstacle-avoidance-drl/pull/4) added the portable Isaac Lab and PX4 simulation workflows and curated replay inputs.

## 2026-12-09 demonstration workflows

- Add Windows one-click and numbered demonstration launchers with report viewing and a persistent Isaac Lab loop.
- Add a native Ubuntu demonstration launcher and ten English desktop entries. An idle run records and independently audits a timed capture before opening the viewer. A repeat run reuses the active scene and keeps the browser dashboard and results available.
- Document the separate platform workflow and the integrated route for an already provisioned Windows-hosted Ubuntu guest.
- Add a Windows helper and setup instructions for a 1920 × 1080 Ubuntu desktop and QEMU window.
- Check demonstration plans in Windows CI and parse the Ubuntu launch scripts in Linux CI.

The `rollback/pre-demo-2026-12-09` branch preserves the preceding `main` at `1530bf00a5b3753f9d3dc1a0e4c4267881635617`. [Preceding release](https://github.com/yahaya251/uav-obstacle-avoidance-drl/commit/1530bf00a5b3753f9d3dc1a0e4c4267881635617)

## 2026-11-26 project release

- Publish the Windows one-click runner with environment checks, three planar profiles, Isaac smoke checks, PPO training, held-out evaluation, and a CUDA throughput sweep.
- Add continuous APF playback across the five Isaac Lab layout families. The Kit window supports pause, resume, and independent episode resets.
- Publish the Ubuntu desktop installer, the verified capture followed by a persistent Gazebo viewer, and one English dashboard. Run live ROS and LiDAR checks in parallel during the timed capture.
- Record the repository structure, commands, evidence files, and recovery procedure in the English project and run guide.

The preceding `main` is commit `dbbd7d6467935b719e83507708762a98d37746d9`. The `rollback/pre-final-2026-11-26` branch pins this snapshot. For a temporary check, check out that branch in a separate working directory. To roll back `main` while preserving history, revert the release commit through a pull request. [Previous release](https://github.com/yahaya251/uav-obstacle-avoidance-drl/commit/dbbd7d6467935b719e83507708762a98d37746d9)

## Previous Windows and Isaac Lab release

- Add native Windows installers and CI, including independent planar and CUDA environments.
- Run fixed-altitude multirotor navigation in Isaac Lab 3.0.0 and Isaac Sim 6.2.0.0 with GPU-batched observations and APF actions.
