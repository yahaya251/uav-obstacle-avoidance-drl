#Requires -Version 7.0
[CmdletBinding()]
param(
    [ValidateSet('Complete', 'Windows')][string]$Target = 'Windows',
    [Parameter(Mandatory)][ValidateSet('All', 'Steps')][string]$Workflow,
    [Parameter(Position = 0)][string]$Step,
    [string]$WorkspaceWindowsDirectory,
    [string]$QGroundControlExe,
    [switch]$UseExistingResults,
    [switch]$NoInstall,
    [switch]$Plan,
    [switch]$NonInteractive
)

$ErrorActionPreference = 'Stop'
$PSNativeCommandUseErrorActionPreference = $false
$repo = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..\..\..'))
$windows = if ($WorkspaceWindowsDirectory) {
    $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($WorkspaceWindowsDirectory)
}
$nativeRuns = Join-Path $repo 'runs\windows'
$nativeRunner = Join-Path $repo 'setup\windows\Run-Windows.ps1'
$powerShell = Join-Path $PSHOME 'pwsh.exe'
$reportViewer = Join-Path $PSScriptRoot 'Show-Results.ps1'
$runId = '{0}-{1}' -f (Get-Date -Format 'yyyyMMdd-HHmmss'), [guid]::NewGuid().ToString('N').Substring(0, 8)
$sessionLog = Join-Path $repo "runs\demonstration\$runId"
$guestShell = 'bash "$HOME/uav-nav-runtime/current/ubuntu-start.sh"'
$script:GuestPrepared = $false
$script:LastNativeRun = $null

$steps = [ordered]@{
    '01' = 'Check Windows dependencies'
    '02' = 'Run optional Windows smoke acceptance'
    '03' = 'Run all planar benchmark profiles and open the plots'
    '04' = 'Train Isaac Lab PPO and open the run report'
    '05' = 'Evaluate PPO and the baselines and open the report'
    '06' = 'Measure Isaac Lab throughput and open the report'
    '07' = 'Open or reuse the Isaac Lab five-scene loop'
    '08' = 'Open or reuse QGroundControl'
    '09' = 'Open Windows results'
}
if ($Target -eq 'Complete') {
    $steps['10'] = 'Open Ubuntu GUI and refresh the English desktop shortcuts'
    $steps['11'] = 'Check Ubuntu dependencies'
    $steps['12'] = 'Audit the 45-second Ubuntu SITL capture'
    $steps['13'] = 'Start or reuse SITL and Gazebo'
    $steps['14'] = 'Check live UAV status and ROS 2'
    $steps['15'] = 'Verify live 360-degree LiDAR'
    $steps['16'] = 'Open the UAV dashboard in Ubuntu'
    $steps['17'] = 'Open Ubuntu results'
    $steps['18'] = 'Open or reuse the Gazebo viewer'
}

function Show-Steps {
    foreach ($number in $steps.Keys) { Write-Host "$number  $($steps[$number])" }
}

if ($Workflow -eq 'All' -and $Step) { throw 'A step number applies only to the Steps launchers.' }
if ($Workflow -eq 'Steps' -and $UseExistingResults) { throw '-UseExistingResults applies only to the one-click launchers.' }
if ($Plan) {
    if ($Workflow -eq 'Steps') {
        Show-Steps
    } else {
        Write-Output 'Open or reuse QGroundControl.'
        if ($Target -eq 'Complete') {
            Write-Output 'Boot or reuse Ubuntu GUI, install English shortcuts, audit SITL, then leave Gazebo, dashboard and results open.'
        }
        if ($UseExistingResults) {
            Write-Output 'Use the latest completed 16-step Windows Full run.'
        } else {
            Write-Output 'Run Windows Full (16 stages, including planar benchmarks, Isaac Lab training, evaluation and throughput).'
        }
        Write-Output 'Open the Windows results and the persistent Isaac Lab loop.'
    }
    return
}

function Confirm-IsaacLicense {
    if ($env:OMNI_KIT_ACCEPT_EULA -eq 'yes') { return }
    Write-Host 'NVIDIA Omniverse license'
    Write-Host 'https://docs.isaacsim.omniverse.nvidia.com/6.2.0/common/NVIDIA_Omniverse_License_Agreement.html'
    if ($NonInteractive -or (Read-Host 'Type YES after reading and accepting the license for this session') -ne 'YES') {
        throw 'NVIDIA license confirmation is required for the selected Isaac Lab action.'
    }
    $env:OMNI_KIT_ACCEPT_EULA = 'yes'
}

function Invoke-WindowsRun([string]$Mode) {
    if ($Mode -notin 'Check', 'Planar') { Confirm-IsaacLicense }
    $summaryPath = $null
    $arguments = @('-NoLogo', '-NoProfile', '-File', $nativeRunner, '-Mode', $Mode, '-NonInteractive')
    if ($NoInstall) { $arguments += '-NoInstall' }
    & $powerShell @arguments |
        ForEach-Object {
            if ($_ -match '^Run summary (.+)$') { $summaryPath = $Matches[1] }
            Write-Host $_
        }
    $exitCode = $LASTEXITCODE
    if ($exitCode -ne 0) { throw "Windows $Mode failed (exit $exitCode). $summaryPath" }
    if (-not $summaryPath -or -not (Test-Path -LiteralPath $summaryPath -PathType Leaf)) {
        throw "Windows $Mode did not produce a run summary. Inspect $nativeRuns."
    }
    $summary = Get-Content -LiteralPath $summaryPath -Raw | ConvertFrom-Json
    if ($summary.status -ne 'completed' -or $summary.mode -ne $Mode) { throw "Incomplete or unexpected run: $summaryPath" }
    return (Split-Path -Parent $summaryPath)
}

function Find-FullRun {
    $runs = Get-ChildItem -LiteralPath $nativeRuns -Directory -Filter '*-full-*' -ErrorAction SilentlyContinue |
        Sort-Object Name -Descending
    foreach ($run in $runs) {
        $summaryPath = Join-Path $run.FullName 'run-summary.json'
        if (-not (Test-Path -LiteralPath $summaryPath -PathType Leaf)) { continue }
        try { $summary = Get-Content -LiteralPath $summaryPath -Raw | ConvertFrom-Json } catch { continue }
        if ($summary.mode -eq 'Full' -and $summary.status -eq 'completed' -and $summary.steps.Count -eq 16 -and
            -not ($summary.steps | Where-Object status -ne 'completed')) { return $run.FullName }
    }
    throw 'No completed 16-step Windows Full run was found. Run the one-click launcher without -UseExistingResults.'
}

function Open-WindowsResults([string]$RunDirectory) {
    if (-not $RunDirectory) { $RunDirectory = Find-FullRun }
    & $reportViewer -RunDirectory $RunDirectory
}

function Open-QGroundControl([switch]$Optional) {
    $portable = Join-Path $repo '.windows\qgc\bin\QGroundControl.exe'
    $candidates = if ($QGroundControlExe) { @($QGroundControlExe) } else {
        if ($windows) { Join-Path $windows 'Apps\QGroundControl-v5.1.5\bin\QGroundControl.exe' }
        $portable
        Join-Path $env:ProgramFiles 'QGroundControl\QGroundControl.exe'
        Join-Path $env:ProgramFiles 'QGroundControl\bin\QGroundControl.exe'
    }
    $qgc = $candidates | Where-Object { Test-Path -LiteralPath $_ -PathType Leaf } | Select-Object -First 1
    if (-not $qgc -and -not ($Optional -or $QGroundControlExe -or $NoInstall)) {
        & (Join-Path $PSScriptRoot 'Install-QGroundControl.ps1')
        $qgc = $portable
    }
    if (-not $qgc) {
        $message = 'QGroundControl was not found. Use step 08 to install a local copy or pass -QGroundControlExe.'
        if ($Optional -and -not $QGroundControlExe) { Write-Host $message; return }
        throw $message
    }
    $qgc = (Resolve-Path -LiteralPath $qgc).Path
    $running = Get-Process QGroundControl -ErrorAction SilentlyContinue | Where-Object Path -eq $qgc
    if ($running) {
        Write-Host 'The project QGroundControl window is already open.'
        return
    }
    New-Item -ItemType Directory -Path $sessionLog -Force | Out-Null
    $options = @{}
    if ($qgc -eq $portable -and (Get-Command Start-Process).Parameters.ContainsKey('Environment')) {
        $profileRoot = Join-Path $repo '.windows\qgc-profile'
        $options.Environment = @{
            USERPROFILE = $profileRoot
            APPDATA = Join-Path $profileRoot 'AppData\Roaming'
            LOCALAPPDATA = Join-Path $profileRoot 'AppData\Local'
            QML_DISK_CACHE_PATH = Join-Path $profileRoot 'QmlCache'
        }
        foreach ($folder in $options.Environment.Values) { [void][IO.Directory]::CreateDirectory($folder) }
    }
    $application = Start-Process @options -FilePath $qgc -WorkingDirectory (Split-Path -Parent $qgc) -WindowStyle Normal `
        -RedirectStandardOutput (Join-Path $sessionLog 'qgroundcontrol.log') `
        -RedirectStandardError (Join-Path $sessionLog 'qgroundcontrol-errors.log') -PassThru
    for ($wait = 0; $wait -lt 40; $wait++) {
        if ($application.WaitForExit(500)) { throw "QGroundControl exited during startup (exit $($application.ExitCode))." }
        $application.Refresh()
        if ($application.MainWindowHandle -ne 0) { Write-Host "QGroundControl is open (PID $($application.Id))."; return }
    }
    throw 'QGroundControl did not show its main window. Check the Windows desktop for a prompt.'
}

function Open-IsaacLoop {
    $pythonScript = Join-Path $repo 'isaac_lab\run.py'
    $running = Get-CimInstance Win32_Process -Filter "Name='python.exe'" | Where-Object {
        $_.CommandLine -and $_.CommandLine.Contains($pythonScript, [StringComparison]::OrdinalIgnoreCase) -and
        $_.CommandLine -match '\s+demo\s+' -and $_.CommandLine -match '(?:^|\s)--loop(?:\s|$)'
    }
    if ($running) {
        Write-Host 'The project Isaac Lab loop is already running.'
        return
    }
    Confirm-IsaacLicense
    New-Item -ItemType Directory -Path $sessionLog -Force | Out-Null
    $stdout = Join-Path $sessionLog 'isaac-loop.log'
    $stderr = Join-Path $sessionLog 'isaac-loop-errors.log'
    $arguments = '-NoLogo -NoProfile -File "{0}" -Mode Demo -NonInteractive' -f $nativeRunner
    if ($NoInstall) { $arguments += ' -NoInstall' }
    $runner = Start-Process -FilePath $powerShell -ArgumentList $arguments -WorkingDirectory $repo -WindowStyle Hidden `
        -RedirectStandardOutput $stdout -RedirectStandardError $stderr -PassThru
    for ($wait = 0; $wait -lt 600; $wait++) {
        if ($wait -and $wait % 30 -eq 0) { Write-Host "Waiting for the first Kit frame ($wait s). See $stdout" }
        if ($runner.WaitForExit(1000)) { throw "Isaac Lab exited during startup (exit $($runner.ExitCode)). Logs: $sessionLog" }
        if (Select-String -LiteralPath $stdout -SimpleMatch 'Looping the APF demonstration.' -Quiet) {
            Write-Host "Isaac Lab is looping. Logs: $sessionLog"
            return
        }
    }
    throw "Isaac Lab has not reached the loop yet. It was left running. Check $sessionLog."
}

function Initialize-GuestConnection {
    if ($script:sshConfig) { return }
    New-Item -ItemType Directory -Path $sessionLog -Force | Out-Null
    $config = Join-Path $sessionLog 'ubuntu-ssh.conf'
    $script:ssh = (Get-Command ssh.exe -CommandType Application).Source
    if (-not $windows) {
        . (Join-Path $repo 'setup\flight-guest\Guest.ps1')
        Connect-FlightGuest -Config $config
        $script:sshConfig = $config
        return
    }
    if (-not (Test-Path -LiteralPath (Join-Path $windows 'Run-Ubuntu-GUI.cmd') -PathType Leaf)) {
        throw 'The explicit Windows workspace does not contain Run-Ubuntu-GUI.cmd. Omit -WorkspaceWindowsDirectory for a standalone guest.'
    }
    $guestDirectory = Join-Path $windows 'Runtime\ubuntu-qemu'
    if ($guestDirectory -match '[\x00-\x1f"%$]' -or $guestDirectory -match '^[\\/]{2}') {
        throw 'Use a local workspace path without SSH expansion characters.'
    }
    $identity = Join-Path $guestDirectory 'guest-identity'
    $knownHosts = Join-Path $guestDirectory 'known_hosts'
    foreach ($file in $identity, $knownHosts) {
        if (-not (Test-Path -LiteralPath $file -PathType Leaf)) { throw "Missing packaged Ubuntu SSH file: $file" }
    }
    $identity = $identity.Replace('\', '/')
    $knownHosts = $knownHosts.Replace('\', '/')
    @"
Host wia3002-ubuntu
    HostName 127.0.0.1
    Port 25196
    User uav
    IdentityFile "$identity"
    UserKnownHostsFile "$knownHosts"
    GlobalKnownHostsFile none
    StrictHostKeyChecking yes
    UpdateHostKeys no
    ClearAllForwardings yes
    ForwardAgent no
    IdentitiesOnly yes
    BatchMode yes
    ConnectTimeout 4
    ServerAliveInterval 15
    ServerAliveCountMax 4
"@ | Set-Content -LiteralPath $config -Encoding utf8
    & (Join-Path $windows 'Run-Ubuntu-GUI.cmd') -NonInteractive
    if ($LASTEXITCODE -ne 0) { throw 'Ubuntu QEMU could not start.' }
    Write-Host 'Waiting for Ubuntu SSH. Sign in on the Ubuntu desktop if prompted.'
    $deadline = [DateTimeOffset]::Now.AddMinutes(4)
    do {
        $probe = & $script:ssh -n -T -F $config wia3002-ubuntu 'test -r "$HOME/uav-nav-runtime/current/ubuntu-start.sh" && printf ready' 2>&1
        if ($LASTEXITCODE -eq 0 -and ($probe -join "`n").Trim() -eq 'ready') { break }
        if ([DateTimeOffset]::Now -ge $deadline) { throw "Ubuntu SSH or the managed project did not become ready. Last response: $probe" }
        Start-Sleep -Seconds 3
    } while ($true)
    $script:sshConfig = $config
}

function Invoke-GuestCommand([string]$Command) {
    & $script:ssh -n -T -F $script:sshConfig wia3002-ubuntu $Command | ForEach-Object { Write-Host $_ }
    if ($LASTEXITCODE -ne 0) { throw "Ubuntu command failed (exit $LASTEXITCODE): $Command" }
}

function New-GuestArchive {
    $tar = (Get-Command tar.exe -CommandType Application).Source
    $staging = Join-Path $sessionLog 'ubuntu-launcher-source'
    New-Item -ItemType Directory -Path $staging -Force | Out-Null
    $files = [ordered]@{ 'ubuntu-start.sh' = 'setup/ubuntu-desktop/start.sh' }
    foreach ($name in 'desktop-action.sh', 'control.py', 'install-desktop.sh') {
        $files[$name] = "setup/ubuntu-desktop/$name"
    }
    if (-not $windows) {
        # Match the passive simulator payload used by setup/macos/bridge.py.
        foreach ($name in 'setup/bootstrap-ubuntu.sh', 'setup/versions.env',
            'src/uav_nav/__init__.py', 'src/uav_nav/core.py',
            'simulation/run.sh', 'simulation/build_assets.py', 'simulation/launch.py',
            'simulation/check.py', 'simulation/dashboard.html', 'simulation/monitor.py',
            'simulation/verify_capture.py', 'simulation/verify_graph.py', 'simulation/verify_scan.py') {
            $files["project/$name"] = $name
        }
    }
    foreach ($name in $files.Keys) {
        $source = Join-Path $repo $files[$name]
        if ((Get-Item -LiteralPath $source).Attributes -band [IO.FileAttributes]::ReparsePoint) {
            throw "Refusing to package a linked file: $source"
        }
        $dest = Join-Path $staging $name
        [void][IO.Directory]::CreateDirectory((Split-Path -Parent $dest))
        [IO.File]::WriteAllText($dest, [IO.File]::ReadAllText($source).Replace("`r`n", "`n"))
    }
    $bundle = "ubuntu-launchers-$runId.tar"
    $archive = Join-Path $sessionLog $bundle
    $bundleFiles = @($files.Keys)
    & $tar -cf $archive -C $staging @bundleFiles
    if ($LASTEXITCODE -ne 0) { throw 'Could not prepare the Ubuntu launcher archive.' }
    return $archive
}

function Update-GuestLaunchers {
    $scp = (Get-Command scp.exe -CommandType Application).Source
    $archive = New-GuestArchive
    $bundle = Split-Path -Leaf $archive
    if ($windows) {
        $guestDeployment = Join-Path $PSScriptRoot 'Install-Guest-Launchers.sh'
        $deployArgs = $bundle
    } else {
        $guestDeployment = Join-Path $PSScriptRoot 'Install-Passive-Guest.sh'
        $deployArgs = "$bundle $((Get-FileHash -LiteralPath $archive -Algorithm SHA256).Hash.ToLowerInvariant())"
    }
    & $scp -B -F $script:sshConfig $archive "wia3002-ubuntu:uav-nav-runtime/$bundle"
    if ($LASTEXITCODE -ne 0) { throw 'Could not transfer the Ubuntu launcher archive over verified SSH.' }
    # Only the installer reads stdin. Interactive menus retain their own input.
    Get-Content -LiteralPath $guestDeployment -Raw |
        & $script:ssh -T -F $script:sshConfig wia3002-ubuntu "tr -d '\r' | bash -s -- $deployArgs" |
        ForEach-Object { Write-Host $_ }
    if ($LASTEXITCODE -ne 0) { throw 'Could not refresh the Ubuntu English desktop launchers.' }
}

function Open-UbuntuDesktop {
    if ($script:GuestPrepared) {
        $null = & $script:ssh -n -T -F $script:sshConfig wia3002-ubuntu "$guestShell demo-ready" 2>&1
        if ($LASTEXITCODE -eq 0) { return }
        $script:GuestPrepared = $false
        $script:sshConfig = $null
    }
    Initialize-GuestConnection
    Update-GuestLaunchers
    Write-Host 'Waiting for the Ubuntu graphical session.'
    $deadline = [DateTimeOffset]::Now.AddMinutes(4)
    do {
        $probe = & $script:ssh -n -T -F $script:sshConfig wia3002-ubuntu "$guestShell demo-ready" 2>&1
        if ($LASTEXITCODE -eq 0) { Write-Host ($probe -join "`n"); break }
        if ([DateTimeOffset]::Now -ge $deadline) { throw "Ubuntu graphical desktop did not become ready. Last response: $probe" }
        Start-Sleep -Seconds 4
    } while ($true)
    $script:GuestPrepared = $true
}

function Invoke-UbuntuAction([string]$Action) {
    Open-UbuntuDesktop
    Invoke-GuestCommand "$guestShell $Action"
}

function Invoke-NumberedStep([string]$Number) {
    if ($Number -notmatch '^\d{1,2}$') { throw 'Choose a number shown on the menu.' }
    $number = $Number.PadLeft(2, '0')
    if (-not $steps.Contains($number)) { throw "Step $number is unavailable in the selected workflow." }
    Write-Host "[$number] $($steps[$number])"
    $workflowModes = @{ '01' = 'Check'; '02' = 'Quick'; '03' = 'Planar'; '04' = 'Train'; '05' = 'Evaluate'; '06' = 'Benchmark' }
    if ($workflowModes.ContainsKey($number)) {
        $result = Invoke-WindowsRun $workflowModes[$number]
        if ($number -ne '01') {
            $script:LastNativeRun = $result
            Open-WindowsResults $result
        }
        return
    }
    switch ($number) {
        '07' { Open-IsaacLoop }
        '08' { Open-QGroundControl }
        '09' { Open-WindowsResults $script:LastNativeRun }
        '10' { Open-UbuntuDesktop }
        '11' { Invoke-UbuntuAction 'preflight' }
        '12' { Invoke-UbuntuAction 'audit' }
        '13' { Invoke-UbuntuAction 'demo-start' }
        '14' { Invoke-UbuntuAction 'demo-steps 04' }
        '15' { Invoke-UbuntuAction 'demo-steps 05' }
        '16' { Invoke-UbuntuAction 'demo-dashboard' }
        '17' { Invoke-UbuntuAction 'demo-results' }
        '18' { Invoke-UbuntuAction 'demo-viewer' }
    }
}

$priorLicense = $env:OMNI_KIT_ACCEPT_EULA
try {
    if ($Workflow -eq 'Steps') {
        if ($Step) { Invoke-NumberedStep $Step; return }
        if ($NonInteractive) { Show-Steps; throw 'Supply a step number when using -NonInteractive.' }
        do {
            Write-Host "`nWIA3002 $Target demonstration steps"
            Show-Steps
            $choice = Read-Host 'Choose a step, or press Enter to leave the windows open and exit'
            if ($choice) {
                try { Invoke-NumberedStep $choice } catch { Write-Warning $_.Exception.Message }
            }
        } while ($choice)
        return
    }

    $errors = [System.Collections.Generic.List[string]]::new()
    try { Open-QGroundControl -Optional } catch { $errors.Add($_.Exception.Message) }
    if ($Target -eq 'Complete') {
        try { Invoke-UbuntuAction 'demo-all' } catch { $errors.Add($_.Exception.Message) }
    }
    try {
        if ($UseExistingResults) {
            $script:LastNativeRun = Find-FullRun
            Write-Host "Using completed Windows run: $script:LastNativeRun"
        } else {
            $script:LastNativeRun = Invoke-WindowsRun 'Full'
        }
        Open-WindowsResults $script:LastNativeRun
    } catch { $errors.Add($_.Exception.Message) }
    try { Open-IsaacLoop } catch { $errors.Add($_.Exception.Message) }
    if ($errors.Count) { throw ($errors -join [Environment]::NewLine) }
    Write-Host 'The demonstration is ready. Visualization windows stay open when this launcher exits.'
} finally {
    $env:OMNI_KIT_ACCEPT_EULA = $priorLicense
}
