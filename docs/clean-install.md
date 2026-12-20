# Clean install and demonstration

[Project explanation](project-explained.md) · [Brief lab introduction](lab-brief.md) · [CPU scan experiment](../research/ScanStudy/README.md)

Use a separate clone for each machine. Copying a virtual environment, a guest disk or a private SSH identity from another installation can invalidate the test. Keep the checkout on a local disk and preserve its directory structure.

Use a fresh study name when the simulation harness changes. Keep prior captures with the code that generated them.

The Gazebo and browser comparisons start at navigation. Each vehicle stops at its measured endpoint while the other vehicle finishes. Compare arrivals, collisions, 24 s timeouts, navigation time, path length and U-trap exit time. Select **Full flight** in the 3D review to inspect the captured stages around the navigation segment. The live telemetry monitor remains untrimmed.

Windows batch launchers can repeat an aborted start once in a separate directory. Eligible causes are failed Gazebo model attachment before arming or loss of simulated battery telemetry before navigation with confirmed disarm. Both require zero decisions and no navigation or terminal event. The launcher retains the failed capture and never retries a navigation outcome. Repeated startup errors stop the batch for review.

Each Gazebo arena has a 12 m square interior. Four overlapping, 2 m thick collision walls rise to 9.5 m and extend into the floor. The scoring boundary stays at 5.8 m from the center on each axis. The replay shows lower rails for visibility. Replays never send commands.

Navigation outcomes and flight integration are scored separately. A collision remains a failed navigation attempt regardless of subsequent recovery. If the simulator stops after a measured collision, the audit checks the original Gazebo poses and contacts, ROS 2 decisions, PX4 acknowledgements, ULog and stop reason. A verified collision with an incomplete recovery has `integration_pass=false` and an unconfirmed disarm has `disarm_s=null`. Neither counts as a complete flight. Stops without complete navigation evidence are rejected.

The simulator stops if a model leaves the room or exceeds the height limits. After a collision the landing request follows a 0.15 s brake. Landing has an 18 s simulation deadline. A tipped, disarmed vehicle goes to contact review after 3 s. If contact precedes its matching pose callback, the audit accepts only the next native pose within 8 ms and before the first braking sample. It records the measured offset.

## Windows 11 x64

Start in Command Prompt with Git available. For a fresh full simulation use a supported RTX driver, a working Windows OpenSSH client, a fast local disk and sufficient memory for the host and a 16 GiB guest. QEMU uses software emulation. Compiling PX4 and the ROS workspace on first boot can take hours. Leave the QEMU window open. The account inside this disposable guest uses local automatic login. Keep the generated private keys, seed image and virtual disk private.

```bat
git clone https://github.com/yahaya251/uav-obstacle-avoidance-drl.git uav
cd uav
Setup-Windows.cmd -Mode Full -Ubuntu -QGroundControl
Setup-Windows.cmd -Mode Check
Check-Project.cmd -NonInteractive
Run-Ubuntu-GUI.cmd
Install-Ubuntu-Steps.cmd
```

- For playback on a machine without RTX or a VM use `Setup-Windows.cmd -Mode Replay`, then `Run-Windows-Demo.cmd -Offline`.
- For Windows simulation alone omit `-Ubuntu`. QGroundControl is optional. Its map can open without a vehicle connection. Check ROS 2 and PX4 using the simulator tests.
- The optional guest installer uses a verified Canonical image, its own QEMU tools, a 100 GiB sparse disk, an independent SSH identity and a pinned host key on 127.0.0.1 port 25196. No existing VM is required. Use only one simulation guest on that port. Wait for the installer to finish before starting the numbered tests.
- To isolate the VM in another directory, set `UAV_GUEST_HOME` to an absolute empty local path in the invoking shell. For double-click launch, put the same absolute directory on one line in the local `.windows/guest-home.txt` file without quotes. The default location is `.windows\ubuntu-qemu`. To inspect a default installation, run `.windows\powershell\pwsh.exe -NoProfile -File setup\flight-guest\Install-CleanGuest.ps1 -Status`. For a custom path add `-GuestHome "your-path"`.
- Read the NVIDIA license when prompted. Start the simulator only if you agree. The installer does not persist consent or replace the machine's Python or PowerShell.
- Run `.windows\powershell\pwsh.exe -NoProfile -File setup\windows\Test-Launchers.ps1` for a quick regression check of the two menus and the archived trajectories. The test does not touch the guest.

## Choose the workflow

| Goal | From the checkout root | Output |
|---|---|---|
| Present the recorded comparison | `Run-Complete-Demo.cmd` | Interactive flight pages, a live paired Isaac Lab loop when available and the recorded Gazebo loop on the configured guest |
| Show Windows visuals | `Run-Windows-Demo.cmd` | Flight pages and the paired loop if available |
| Run the full research study | `Run-Complete.cmd -Study trial01` | Three training seeds, scene and checkpoint tests, additional layouts, fresh PX4 SITL flights and viewers |
| Test the published actor in SITL | `Run-Final-Test.cmd -Study trial02` | New main, approach and virtual-goal flights with saved Isaac inputs |
| Inspect a completed study | `Check-Project.cmd -Study trial01` | Offline verification of the recorded inputs, raw measurements and views |
| Present your new results | `Run-Complete-Demo.cmd -Study trial01` | Viewers linked to the named run |
| Run one additional flight | `Run-Live-Flight.cmd -Case u_trap-50009+PPO` | Separate single-run evidence and 3D review |
| Run the independent baseline suite | `Run-Windows.cmd -Mode Full -NoInstall` | 16 stages under `runs/windows` |
| Show the baseline and passive telemetry | `setup\windows\Run-Demonstration.cmd -Target Complete -UseExistingResults` | Existing Windows results, five-scene loop, guest dashboard and passive simulator |

The passive example with `-UseExistingResults` requires a completed 16-stage Windows run. The passive demo uses its own SITL process. Finish active acquisition before starting it. Use the in-guest stop action for the passive monitor before requesting another fresh flight. Do not compare playback wall time with simulated navigation time. A successfully verified collision or timeout is still a controller failure. A successful landing is separate from reaching the target.

## Numbered workflows

Run `Run-Complete-Steps.cmd` for all 19 entries. Use `Run-Windows-Steps.cmd` for the 12 Windows entries. Append a two-digit number to run a single item. For a new full study, use the same unused name on every command. A complete example follows.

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
