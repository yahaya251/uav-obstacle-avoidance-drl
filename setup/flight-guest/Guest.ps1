#Requires -Version 7.0
# Local ARM QEMU guest only. No host keys, SSH credentials or guest images are distributed.
function Get-FlightGuestHome {
    $stateDir = Join-Path $PSScriptRoot '..\..\.windows'
    $override = Join-Path $stateDir 'guest-home.txt'
    $path = if ($env:UAV_GUEST_HOME) {
        $env:UAV_GUEST_HOME
    } elseif (Test-Path -LiteralPath $override -PathType Leaf) {
        ([string](Get-Content -LiteralPath $override -Raw -Encoding utf8)).Trim()
    } else {
        Join-Path $stateDir 'ubuntu-qemu'
    }
    if (!$path -or ![IO.Path]::IsPathFullyQualified($path) -or $path -match '[\x00-\x1f,"%$]' -or $path -match '^[\\/]{2}') {
        throw 'Use one absolute local directory without commas or SSH expansion characters in UAV_GUEST_HOME or .windows/guest-home.txt.'
    }
    return [IO.Path]::GetFullPath($path)
}

function Get-FlightGuestConfig {
    $homeDir = Get-FlightGuestHome
    $identity = (Join-Path $homeDir 'guest-identity').Replace('\','/')
    $hosts = (Join-Path $homeDir 'known_hosts').Replace('\','/')
    foreach ($file in $identity, $hosts) {
        if (!(Test-Path -LiteralPath $file -PathType Leaf) -or !(Get-Item -LiteralPath $file).Length) {
            throw "Missing $file. Set UAV_GUEST_HOME to your local VM folder containing a private guest-identity and an independently verified known_hosts entry for [127.0.0.1]:25196."
        }
    }
    foreach ($tool in 'ssh.exe','scp.exe','tar.exe') {
        $null = Get-Command $tool -CommandType Application -ErrorAction Stop
    }
    return @"
Host wia3002-ubuntu
    HostName 127.0.0.1
    Port 25196
    User uav
    IdentityFile "$identity"
    UserKnownHostsFile "$hosts"
    GlobalKnownHostsFile none
    StrictHostKeyChecking yes
    UpdateHostKeys no
    ClearAllForwardings yes
    ForwardAgent no
    IdentitiesOnly yes
    BatchMode yes
    ConnectTimeout 5
    ServerAliveInterval 20
    ServerAliveCountMax 6
"@
}

function Start-FlightGuest {
    $listeners = [Net.NetworkInformation.IPGlobalProperties]::GetIPGlobalProperties().GetActiveTcpListeners()
    if ($listeners | Where-Object { $_.Port -eq 25196 -and $_.Address.Equals([Net.IPAddress]::Loopback) }) {
        Write-Host 'Reusing the existing local guest listener. SSH still requires the pinned host key.'
        return
    }
    $launcher = Join-Path (Get-FlightGuestHome) 'Launch-Ubuntu-ARM.ps1'
    if (!(Test-Path -LiteralPath $launcher -PathType Leaf)) {
        $launcher = Join-Path $PSScriptRoot 'Launch-Ubuntu-ARM.ps1'
        if (!(Test-Path -LiteralPath (Join-Path (Get-FlightGuestHome) 'boot/Image') -PathType Leaf)) {
            throw 'Start the Ubuntu ARM QEMU desktop with localhost forwarding on port 25196. For the bundled launcher use UAV_GUEST_HOME and see setup/flight-guest/Launch-Ubuntu-ARM.ps1 -Plan.'
        }
    }
    & (Join-Path $PSHOME 'pwsh.exe') -NoProfile -NoLogo -File $launcher
    if ($LASTEXITCODE) { throw 'The local Ubuntu launcher failed.' }
}

function Connect-FlightGuest([string]$Config) {
    Get-FlightGuestConfig | Set-Content -LiteralPath $Config -Encoding utf8NoBOM
    Start-FlightGuest
    $deadline = [DateTime]::UtcNow.AddMinutes(5)
    $probe = 'test "$HOME" = /home/uav && grep -qa linux,dummy-virt /sys/firmware/devicetree/base/compatible && test -r uav_project/ros2_ws/install/setup.bash && test -x uav_project/src/PX4-Autopilot/build/px4_sitl_default/bin/px4 && test -x uav_project/install/xrce/bin/MicroXRCEAgent'
    # An interrupted Windows installer can leave its systemd job running for hours.
    # Only follow a local, pinned NoCloud guest with the expected installer marker.
    $check = @'
if test -f /var/lib/flight-seed && test "$(hostname)" = cleanarm; then
    if systemctl is-active --quiet flight-provision; then
        echo "Ubuntu is installing flight dependencies. Waiting for provisioning to finish."
        bash uav/setup/flight-guest/provision.sh follow || exit 42
    fi
    # On cold boots SSH can accept connections before the automatic XFCE session exists.
    if test -f "$HOME/.flight-install-complete"; then
        remaining=60
        until pgrep -u uav -x xfdesktop >/dev/null && test -S "/run/user/$(id -u)/bus" &&
              DISPLAY=:0 XAUTHORITY="$HOME/.Xauthority" xrandr --current >/dev/null 2>&1; do
            if test "$remaining" -eq 60; then echo "Waiting for the Ubuntu desktop to start."; fi
            test "$remaining" -gt 0 || exit 43
            remaining=$((remaining-1))
            sleep 2
        done
    fi
fi
'@
    $check = $check.Replace("`r",'') + "`n" + $probe
    do {
        & ssh.exe -F $Config wia3002-ubuntu $check
        if (!$LASTEXITCODE) { return }
        if ($LASTEXITCODE -eq 42) { throw 'Guest installation failed. Inspect ~/flight-install.log and re-run Install-CleanGuest.ps1 for this guest.' }
        if ($LASTEXITCODE -eq 43) { throw 'Ubuntu is reachable but its graphical session is unavailable. Check LightDM and the local XFCE session in the guest.' }
        if ($LASTEXITCODE -ne 255) { throw 'Guest check failed. Run bash setup/flight-guest/bootstrap.sh check on the project ARM QEMU desktop.' }
        if ([DateTime]::UtcNow -ge $deadline) { throw 'The pinned local simulation guest is unavailable. Verify the VM, identity and trusted host key.' }
        Start-Sleep -Seconds 3
    } while ($true)
}
