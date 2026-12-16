# Ubuntu ARM flight guest for Windows

For a new Windows x64 machine, run `Setup-Windows.cmd -Mode Full -Ubuntu -QGroundControl` from the local checkout. This includes guest setup. The installer uses the bundled PowerShell 7 and Python, plus the Windows OpenSSH client, `tar.exe` and `curl.exe`. The GUI uses 8 virtual CPUs, 16 GiB of RAM and a 1920×1080 desktop. The standalone disk grows on demand up to 100 GiB. Allow additional free memory and storage for Windows and any simultaneous Isaac runs.

To install only the guest after Windows setup, run these commands from PowerShell at the checkout root.

```powershell
$pwsh = ".\.windows\powershell\pwsh.exe"
$installer = ".\setup\flight-guest\Install-CleanGuest.ps1"
& $pwsh -NoProfile -File $installer -Plan
& $pwsh -NoProfile -File $installer
```

The installer and launchers look for `UAV_GUEST_HOME`, then a single absolute directory in the local `.windows\guest-home.txt` file, then `.windows\ubuntu-qemu` in this checkout. To use an external directory from Explorer after a restart, save its path in that file without quotation marks. Use a local directory without commas. An explicit `-GuestHome` overrides these choices for one installer call. The installer preserves unrelated nonempty directories. Only one guest can use `127.0.0.1:25196` at a time.

## Installation stages

1. The script downloads pinned 7-Zip and QEMU archives and an official Ubuntu 24.04 ARM64 cloud image. It checks each hash before use. The VM uses a direct kernel boot and a standalone QCOW2 disk. `-StageOnly` stops here without starting another VM.
2. The script creates a per-machine SSH key pair and pins the matching server identity locally before the first connection. The private NoCloud seed configures an auto-login XFCE desktop for the local simulation account. This account has passwordless sudo inside the VM. Keep this disposable guest and the entire guest directory private. Never distribute the seed, disk or key material.
3. The GUI stays open while a systemd job inside Ubuntu installs the desktop and simulator stack. The initial ARM emulation and C++ builds can take hours. Keep Windows awake and leave Ubuntu running. `-Detach` returns after the job starts. Re-run with `-Status` to inspect the service. Re-running the ordinary installer follows a running job or retries an incomplete install.
4. After the dependency check passes, run `Install-Ubuntu-Steps.cmd` to deploy the project desktop entries. Use `Run-Ubuntu-GUI.cmd` for later boots. Deployment checks the guest key and waits for an active installation.

## Troubleshooting

Look in the guest directory for `firstboot.log`, `ubuntu-serial-*.log` and `qemu-stderr-*.log`. In Ubuntu, inspect `~/flight-install.log` and `~/flight-sources.log`. To check the managed dependency paths directly, run

```bash
bash ~/uav/setup/flight-guest/bootstrap.sh check
```

If the host key differs, check which VM owns port 25196 and which directory you selected. Preserve the pinned key and any existing VM. If a checksum fails, confirm the upstream release before using a replacement download.

An existing prepared ARM QEMU machine can still use the manual `bootstrap.sh install`, `link` and `check` modes. The clean installer does not adopt existing disks.
