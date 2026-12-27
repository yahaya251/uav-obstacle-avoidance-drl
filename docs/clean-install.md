# Clean install and demonstration

[Project explanation](project-explained.md) · [Brief lab introduction](lab-brief.md) · [CPU scan experiment](../research/ScanStudy/README.md)

Use a separate clone for each machine. Copying a virtual environment, a guest disk or a private SSH identity from another installation can invalidate the test. Keep the checkout on a local disk and preserve its directory structure.

Use a fresh study name when the simulation harness changes. Keep prior captures with the code that generated them.

## Current Qingyun-2 workflow

Open [the recorded comparison](../research/Platform/Fixtures/Review.html) directly from disk to review two Gazebo runs and one common set of Isaac Lab results. No Python or simulator is needed for browser playback.

## Windows 11 x64

Start in Command Prompt with Git available. For a fresh full simulation use a supported RTX driver, a working Windows OpenSSH client, a fast local disk and sufficient memory for the host and a 16 GiB guest. QEMU uses software emulation. Compiling PX4 and the ROS workspace on first boot can take hours. Leave the QEMU window open. The account inside this disposable guest uses local automatic login. Keep the generated private keys, seed image and virtual disk private.

```bat
git clone https://github.com/yahaya251/uav-obstacle-avoidance-drl.git uav
cd uav
Setup-Windows.cmd -Mode Full -Ubuntu -QGroundControl
Setup-Windows.cmd -Mode Check
Run-Qingyun.cmd -Mode Check -NonInteractive
Run-Ubuntu-GUI.cmd
Run-Qingyun.cmd -Mode Environment
Run-Qingyun-Ubuntu.cmd -NonInteractive
```

- For playback on a machine without RTX or a VM use `Setup-Windows.cmd -Mode Replay`, then `Run-Qingyun.cmd -Offline`.
- For Windows simulation alone omit `-Ubuntu`. QGroundControl is optional. Its map can open without a vehicle connection. Check ROS 2 and PX4 using the simulator tests.
- The optional guest installer uses a verified Canonical image, its own QEMU tools, a 100 GiB sparse disk, an independent SSH identity and a pinned host key on 127.0.0.1 port 25196. No existing VM is required. Use only one simulation guest on that port. Wait for the installer to finish before starting the numbered tests.
- To isolate the VM in another directory, set `UAV_GUEST_HOME` to an absolute empty local path in the invoking shell. For double-click launch, put the same absolute directory on one line in the local `.windows/guest-home.txt` file without quotes. The default location is `.windows\ubuntu-qemu`. To inspect a default installation, run `.windows\powershell\pwsh.exe -NoProfile -File setup\flight-guest\Install-CleanGuest.ps1 -Status`. For a custom path add `-GuestHome "your-path"`.
- Read the NVIDIA license when prompted. Start the simulator only if you agree. The installer does not persist consent or replace the machine's Python or PowerShell.
- Run `.windows\powershell\pwsh.exe -NoProfile -File setup\windows\Test-Launchers.ps1` for a quick regression check of the current and historical menus and the archived trajectories. The test does not touch the guest.

### First use

1. Wait for the guest configuration to finish. The configuration check detects the local guest settings. Only a successful SSH connection and a simulator run exercise the guest itself.
2. For the latest interactive examples run `Run-Qingyun.cmd`, `Run-Qingyun-Isaac.cmd` and `Run-Qingyun-Ubuntu.cmd`. These open the offline browser, a live fixed-height comparison and the first Gazebo recording respectively. The Ubuntu actions appear in **Qingyun-2 Simulation**. Close displays manually when you are finished.
3. For fresh flights, reserve the simulation guest for one active batch. Run `Run-Qingyun-Full.cmd -Run example01`. In the interactive workflow the browser monitor displays the new simulation. The automated display check covers six shared scenes and the three Isaac regression cases. The Stress step checks missing sectors with Torch and repeats seven conditions through 4,200 Isaac Lab episodes. After the audit, the interactive workflow opens the new review, the live Isaac comparison and the new Gazebo replay. To skip displays use `-NonInteractive -Headless` after the simulation license has been accepted.
4. Use `Run-Qingyun.cmd -Mode Audit -Run example01` to recheck the data or `Run-Qingyun.cmd -Run example01` to reopen the review without collecting flights. CPU, Isaac Lab and the two Gazebo batches must belong to the same campaign. A repeated run needs another name. To include the three additional matched rooms, add `-WithRegression` to Full when starting the campaign, or run `Run-Qingyun.cmd -Mode Regression -Run example01` after the audit. Do not start two acquisitions together.
5. For training and stage-by-stage commands follow the [twelve-step menu](../research/Platform/README.md#run-a-new-comparison). The new study uses a 0.3394 m horizontal radius and a ±5.6606 m center boundary. The hardware assumptions and clocks are in the [profile notes](../research/Platform/README.md#from-the-hardware-information-to-the-model).

The host Python environment is normally `.venv-planar`. `UAV_PLANAR_VENV` and `UAV_ISAAC_VENV` select existing virtual environments. The host requires the flight dependencies. The GPU process requires its own compatible Isaac Sim and Isaac Lab installation. An interactive Kit process prompts for the NVIDIA license if needed. Noninteractive execution expects prior acceptance in that session.

### Shortcuts for the current experiment

| Command | Action |
| --- | --- |
| `Run-Complete-Demo.cmd` | Browser replay, live Isaac Lab and Ubuntu Gazebo replay on a configured host. Append `-Offline` for the browser alone. |
| `Run-Loss-Review.cmd`, `Run-Transfer-Review.cmd` | Browser views for 4,200 Isaac Lab records or the three same-room comparisons. Append `-Run example01` after steps 11 or 12 for your own results. |
| `Run-Windows-Demo.cmd` | Browser and Isaac Lab only. The live loop uses the active actor. Press Space to pause or resume it. |
| `Run-Complete.cmd` or `Run-Final-Test.cmd` | Full evaluation with the selected release weights. Supply an unused name with `-Run`. |
| `Run-Complete-Steps.cmd` or `Run-Windows-Steps.cmd` | Current interactive menu, or its seven host-only entries with the original menu numbers. Use numbers inside this menu. |
| `Run-Flight-3D.cmd`, `Run-Flight-Review.cmd`, `Run-Isaac-Review.cmd` | Offline recording. The last shortcut starts on Isaac Lab. |
| `Check-Project.cmd`, `Run-Flight-Log.cmd` | Check the published review, or open the searchable flight index. |
| `Run-PPO-Compare.cmd` | Live paired Isaac Lab display. Reuses a running display with the same actor and profile. |
| `Install-Ubuntu-Steps.cmd`, `Run-Gazebo-Flight.cmd` | Install the three desktop actions, or install and play the first recorded Gazebo comparison and the three extra layouts when available. |
| `Run-Live-Flight.cmd -Run extra01 -Case staggered-50012+PPO` | Capture and verify one simulator diagnostic. The default is the single post with the selected actor. Choose any paired ID with `+PPO` or `+APF`. Excluded from the comparison. |

For the complete presentation of an audited campaign, run `Run-Complete-Demo.cmd -Run example01`. This selects its recorded paths for both the browser and Ubuntu. The live Isaac Lab window computes new demonstration movements with that campaign's actor. Existing windows remain open. The three desktop launchers always point to the most recently installed package. To restore the packaged first round use `Install-Ubuntu-Steps.cmd` with no run argument.

On the Ubuntu desktop, open **Qingyun-2 Simulation**. Choose **01 Check records** for the outcome table, **02 Play Gazebo scenes** for the timed top view, or **03 Inspect Gazebo in 3D** for the perspective view. Use 02 during presentations on software graphics. It displays position, time, goal gap and height from the recorded flights. The 3D view may advance more slowly. The local C++ plugin builds on the first launch. Leave the terminal open during the build. Run `bash setup/flight-guest/bootstrap.sh check` inside the managed guest if it reports missing build tools. See the [playback notes](../research/Platform/README.md#compare-trajectories-in-gazebo).

For new measurements use `Run-Qingyun` modes. A positional number on a compatibility launcher, an explicit `-Study` or a historical option such as `-UseExistingResults` selects the earlier experiment. Keep its names, reports and measurements separate.

## Historical X500 workflows

The rest of this guide documents the earlier X500 and passive baselines. These examples have a different vehicle radius and observation model. Use `Install-Ubuntu-Steps.cmd -Study study01` for the legacy desktop menu.

The Gazebo and browser comparisons start at navigation. Each vehicle stops at its measured endpoint while the other vehicle finishes. Compare arrivals, collisions, 24 s timeouts, navigation time, path length and U-trap exit time. Select **Full flight** in the 3D review to inspect the captured stages around the navigation segment. The live telemetry monitor remains untrimmed.

Windows batch launchers can repeat an aborted start once in a separate directory. Eligible causes are failed Gazebo model attachment before arming or loss of simulated battery telemetry before navigation with confirmed disarm. Both require zero decisions and no navigation or terminal event. The launcher retains the failed capture and never retries a navigation outcome. Repeated startup errors stop the batch for review.

Each Gazebo arena has a 12 m square interior. Four overlapping, 2 m thick collision walls rise to 9.5 m and extend into the floor. The scoring boundary stays at 5.8 m from the center on each axis. The replay shows lower rails for visibility. Replays never send commands.

Navigation outcomes and flight integration are scored separately. A collision remains a failed navigation attempt regardless of subsequent recovery. If the simulator stops after a measured collision, the audit checks the original Gazebo poses and contacts, ROS 2 decisions, PX4 acknowledgements, ULog and stop reason. A verified collision with an incomplete recovery has `integration_pass=false` and an unconfirmed disarm has `disarm_s=null`. Neither counts as a complete flight. Stops without complete navigation evidence are rejected.

The simulator stops if a model leaves the room or exceeds the height limits. After a collision the landing request follows a 0.15 s brake. Landing has an 18 s simulation deadline. A tipped, disarmed vehicle goes to contact review after 3 s. If contact precedes its matching pose callback, the audit accepts only the next native pose within 8 ms and before the first braking sample. It records the measured offset.

## Choose the workflow

| Goal | From the checkout root | Output |
|---|---|---|
| Present the recorded comparison | `Run-Complete-Demo.cmd -Study study01` | Interactive flight pages, a live paired Isaac Lab loop when available and the recorded Gazebo loop on the configured guest |
| Show Windows visuals | `Run-Windows-Demo.cmd -Study study01` | Flight pages and the paired loop if available |
| Run the full research study | `Run-Complete.cmd -Study trial01` | Three training seeds, scene and checkpoint tests, additional layouts, fresh PX4 SITL flights and viewers |
| Test the published actor in SITL | `Run-Final-Test.cmd -Study trial02` | New main, approach and virtual-goal flights with saved Isaac inputs |
| Inspect a completed study | `Check-Project.cmd -Study trial01` | Offline verification of the recorded inputs, raw measurements and views |
| Present your new results | `Run-Complete-Demo.cmd -Study trial01` | Viewers linked to the named run |
| Run one additional flight | `Run-Live-Flight.cmd -Study trial01 -Case u_trap-50009+PPO` | Separate single-run evidence and 3D review |
| Run the independent baseline suite | `Run-Windows.cmd -Mode Full -NoInstall` | 16 stages under `runs/windows` |
| Show the baseline and passive telemetry | `setup\windows\Run-Demonstration.cmd -Target Complete -UseExistingResults` | Existing Windows results, five-scene loop, guest dashboard and passive simulator |

The passive example with `-UseExistingResults` requires a completed 16-stage Windows run. The passive demo uses its own SITL process. Finish active acquisition before starting it. Use the in-guest stop action for the passive monitor before requesting another fresh flight. Do not compare playback wall time with simulated navigation time. A successfully verified collision or timeout is still a controller failure. A successful landing is separate from reaching the target.

## Numbered workflows

Run `Run-Complete-Steps.cmd -Study study01` for all 19 entries. Use `Run-Windows-Steps.cmd -Study study01` for the 12 Windows entries. Append a two-digit number to run a single item. For a new full study, use the same unused name on every command. A complete example follows.

```bat
Run-Complete-Steps.cmd 01
Run-Windows-Steps.cmd 02 -Study trial03
Run-Windows-Steps.cmd 03 -Study trial03
Run-Windows-Steps.cmd 16 -Study trial03
Run-Windows-Steps.cmd 19 -Study trial03
Run-Complete-Steps.cmd 10
Run-Complete-Steps.cmd 04 -Study trial03
Run-Complete-Steps.cmd 13 -Study trial03
Run-Complete-Steps.cmd 17 -Study trial03
Run-Complete-Steps.cmd 08 -Study trial03
Run-Complete-Steps.cmd 12 -Study trial03
Run-Complete-Steps.cmd 09 -Study trial03
Run-Windows-Steps.cmd 05 -Study trial03
Run-Complete-Steps.cmd 06 -Study trial03
Run-Windows-Steps.cmd 07 -Study trial03
Run-Windows-Steps.cmd 14 -Study trial03
Run-Windows-Steps.cmd 15 -Study trial03
Run-Windows-Steps.cmd 18 -Study trial03
```

Steps 02 and 03 train and evaluate. Steps 16 and 19 run the checkpoint and new-layout comparisons and require the trained checkpoints. Step 10 opens Ubuntu. Steps 04, 13 and 17 collect the three sets of 14, 14 and 6 measurements. Step 08 rebuilds derived views from verified records. Step 12 checks the outputs. Step 09 refreshes the guest desktop. Steps 05, 06, 07, 14, 15 and 18 open the two simulator viewers, comparisons, flight log, Isaac trajectories and 3D flight review. Step 11 is optional and always collects an extra flight. Run it before the Gazebo replay if needed.

For presentation only, append `-UseExistingResults` to the desired review stage and omit the study name to select `study01`. This reserved study contains exported inputs and historical trajectories. Keep generated files under `research/FlightStudy/Runs`, `Displays`, `Logs` and `Review` local. Do not publish private notes or credentials.

On the Ubuntu desktop, select the shortcut by English name. **Demo - All Six Scenes** opens recorded motion. **Run One Live Flight** acquires a new measurement. **Full Ubuntu Run and Demo** starts the guest workflow. Running the complete Windows study and the full guest study back to back produces separate records. The passive monitor also has its own menu at `setup\windows\Run-Demonstration-Steps.cmd -Target Complete`.

## Recovery

If a guest dependency fails, inspect `~/flight-install.log` in that VM. Correct the first failure and rerun the guest installer with the same guest directory. For a previously started full study use `Run-Complete.cmd -Study trial01 -Resume`. For the published actor use `Run-Final-Test.cmd -Study trial02 -Resume`. Already verified flights are retained. A partially written training directory needs a new study name. Preserve it for diagnosis. Never edit the observation files or substitute a different actor midway through a study.

For setup details see [development environments](environment-setup.md).
