#Requires -Version 7.0
# Prepare an isolated Ubuntu ARM machine entirely under GuestHome. No host installation.
[CmdletBinding()]
param(
    [string]$GuestHome,
    [string]$Python,
    [switch]$Plan,
    [switch]$StageOnly,
    [switch]$Detach,
    [switch]$Status
)
$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot 'Guest.ps1')
if (!$PSBoundParameters.ContainsKey('GuestHome')) { $GuestHome = Get-FlightGuestHome }
if ([string]::IsNullOrWhiteSpace($GuestHome)) { throw 'Choose a local directory for -GuestHome.' }
$repo = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..\..'))
$root = [IO.Path]::GetFullPath($GuestHome, $PWD.Path)
if ($root.Contains(',') -or $root.StartsWith('\\') -or $root -match '[\x00-\x1f"%$]') {
    throw 'Choose a local VM path without commas or SSH expansion characters.'
}
if ($Plan) {
    [ordered]@{
        guestHome=$root; os='Ubuntu 24.04 ARM64'; mode='QEMU TCG, 8 virtual CPUs, 16 GiB RAM'
        disk='100 GiB sparse standalone QCOW2'; ssh='127.0.0.1:25196'
        source='Canonical cloud release 20261213'; tools='QEMU 11.1.0 and 7-Zip 26.06'
        desktop='XFCE auto-login'; steps='Create keys, verify boot, install simulator, verify GUI'
    } | ConvertTo-Json
    return
}
if (!$IsWindows) { throw 'Use Windows x64 and PowerShell 7.' }
foreach ($tool in 'curl.exe','ssh-keygen.exe','ssh.exe','scp.exe','tar.exe') {
    $null = Get-Command $tool -CommandType Application -ErrorAction Stop
}
if ($Status -and ($StageOnly -or $Detach)) { throw 'Use -Status by itself.' }
$marker = Join-Path $root 'flight-guest-v1'
if (Test-Path -LiteralPath $root) {
    $folder = Get-Item -LiteralPath $root -Force
    if (!$folder.PSIsContainer -or $folder.LinkType) { throw 'Choose a normal, local guest directory.' }
    if (!(Test-Path -LiteralPath $marker -PathType Leaf) -and (Get-ChildItem -LiteralPath $root -Force)) {
        throw 'Preserving an unmanaged nonempty directory. Choose a new -GuestHome.'
    }
} elseif (!$Status) {
    $null = [IO.Directory]::CreateDirectory($root)
}
if ($Status -and !(Test-Path -LiteralPath $marker -PathType Leaf)) { throw 'No managed installation here.' }
if (!(Test-Path -LiteralPath $marker)) {
    '*' | Set-Content -LiteralPath (Join-Path $root '.gitignore') -Encoding ascii
    'Local ARM guest' | Set-Content -LiteralPath $marker -Encoding ascii
}
function Receive-VerifiedFile([string]$Uri, [string]$File, [string]$Hash, [string]$Type = 'SHA256') {
    if (!(Test-Path -LiteralPath $File -PathType Leaf)) {
        Write-Host "Downloading $File"
        & curl.exe -fsSL --proto '=https' --proto-redir '=https' --retry 3 --output "$File.part" $Uri
        if ($LASTEXITCODE) { throw "Download failed for $File" }
        if ((Get-FileHash -LiteralPath "$File.part" -Algorithm $Type).Hash -ne $Hash) {
            throw "Unexpected $Type for $File. Verify the upstream release before retrying."
        }
        Move-Item -LiteralPath "$File.part" -Destination $File
    } elseif ((Get-FileHash -LiteralPath $File -Algorithm $Type).Hash -ne $Hash) {
        throw "Unexpected $Type for existing $File. Preserving the file."
    }
}
function Expand-FlightArchive([string]$Tool, [string]$Archive, [string]$Path, [string[]]$Members = @()) {
    & $Tool x -y $Archive "-o$Path" @Members
    if ($LASTEXITCODE) { throw "Failed to extract $Archive" }
}
function Initialize-FlightDisk {
    $interpreter = $Python
    if (!$interpreter) {
        $interpreter = Get-ChildItem -Path (Join-Path $repo '.windows\python\cpython-3.12.*\python.exe') `
            -File -ErrorAction SilentlyContinue | Select-Object -First 1 -ExpandProperty FullName
    }
    if (!$interpreter) { $interpreter = (Get-Command python.exe -CommandType Application).Source }
    & $interpreter -c 'import sys; assert sys.version_info >= (3, 10)'
    if ($LASTEXITCODE) { throw 'Run Setup-Windows.cmd first or specify -Python with Python 3.10 or later.' }
    Receive-VerifiedFile 'https://github.com/ip7z/7zip/releases/download/26.04/7zr.exe' '7zr.exe' `
        '256feca8e274e5da655e2a284fabafd9f554365eb164862089dacd4e8276d282'
    Receive-VerifiedFile 'https://www.7-zip.org/a/7z2606-x64.exe' '7z2606-x64.exe' `
        '9b697f65ecc2d9b0152f5ee96d72dde522a7827690349d9307935dacf40f42ec'
    Receive-VerifiedFile 'https://qemu.weilnetz.de/w64/2026/qemu-w64-setup-20260811.exe' 'qemu-w64.exe' `
        '5bcf9eed634e8575a37b74f445af41a2fe4106da512d0c30c368301d4c105037fdfab40a5287367a28a957624cddebbc8c07e16c88ab6634f554cdf3d16bf543' SHA512
    Receive-VerifiedFile 'https://cloud-images.ubuntu.com/releases/noble/release-20261213/ubuntu-24.04-server-cloudimg-arm64.img' 'ubuntu-24.04.img' `
        'ea34206e23c020547e9545654f3ac9369bfd6e02b5d29e0686b143a14cbe73a7'
    Expand-FlightArchive '.\7zr.exe' '7z2606-x64.exe' '7zip' @('7z.exe','7z.dll')
    Expand-FlightArchive '.\7zip\7z.exe' 'qemu-w64.exe' 'qemu'
    # This verified image stores /boot on GPT partition 2.
    Expand-FlightArchive '.\7zip\7z.exe' 'ubuntu-24.04.img' '.' @('2.img')
    & .\7zip\7z.exe e -y '2.img' '-oboot' 'vmlinuz-*-generic' 'initrd.img-*-generic'
    if ($LASTEXITCODE) { throw 'Cannot extract the ARM64 boot files.' }
    $disk = 'ubuntu-windows.qcow2'
    if (Test-Path -LiteralPath $disk) { throw 'Preserving the existing disk. Choose another -GuestHome.' }
    & $interpreter -I (Join-Path $PSScriptRoot 'prepare_seed.py')
    if ($LASTEXITCODE) { throw 'Local disk initialization failed.' }
    # NoCloud carries the server key. Match the private ACL set by OpenSSH.
    $privateAcl = Get-Acl -LiteralPath 'guest-identity'
    Set-Acl -LiteralPath 'seed.raw' -AclObject $privateAcl
    Copy-Item -LiteralPath 'ubuntu-24.04.img' -Destination $disk
    & .\qemu\qemu-img.exe resize $disk 100G
    if ($LASTEXITCODE) { throw 'Virtual disk expansion failed.' }
    'Ready' | Set-Content -LiteralPath 'stage-complete' -Encoding ascii
}
$previousHome = $env:UAV_GUEST_HOME
$previousRoot = $env:UAV_GUEST_ROOT
$env:UAV_GUEST_HOME = $root
$env:UAV_GUEST_ROOT = '/dev/vda1'
Push-Location -LiteralPath $root
try {
    if (!(Test-Path -LiteralPath 'stage-complete' -PathType Leaf)) {
        if ($Status) { throw 'The installer has not completed disk preparation.' }
        Initialize-FlightDisk
    }
    Write-Host "Private guest data in $root. Never distribute this folder."
    if ($StageOnly) { return }
    $config = Join-Path $root 'guest.conf'
    if ($Status) {
        & ssh.exe -F $config wia3002-ubuntu 'bash uav/setup/flight-guest/provision.sh status'
        if ($LASTEXITCODE) { throw 'Check the Ubuntu guest and installation log.' }
        return
    }
    Get-FlightGuestConfig | Set-Content -LiteralPath $config -Encoding utf8NoBOM
    Start-FlightGuest
    $deadline = [DateTime]::UtcNow.AddMinutes(10)
    do {
        & ssh.exe -F $config wia3002-ubuntu 'test -f /var/lib/flight-seed && test "$(hostname)" = cleanarm' 2>&1 |
            Set-Content -LiteralPath 'firstboot.log'
        if (!$LASTEXITCODE) { break }
        if ((Get-Content 'firstboot.log' -Raw) -match 'Host key verification failed|REMOTE HOST IDENTIFICATION HAS CHANGED') {
            throw 'Port 25196 is occupied by a different host. Preserving both machines.'
        }
        if ([DateTime]::UtcNow -ge $deadline) { throw 'Ubuntu first boot timed out. Inspect firstboot.log and ubuntu-serial-*.log.' }
        Start-Sleep -Seconds 4
    } while ($true)
    $archive = Join-Path $root 'provision.tar.gz'
    & tar.exe -czf $archive -C $repo setup/versions.env setup/bootstrap-ubuntu.sh `
        setup/flight-guest/bootstrap.sh setup/flight-guest/desktop.sh setup/flight-guest/provision.sh
    if ($LASTEXITCODE) { throw 'Cannot package guest setup scripts.' }
    & scp.exe -F $config $archive 'wia3002-ubuntu:provision.tar.gz'
    if ($LASTEXITCODE) { throw 'Cannot transfer guest setup scripts.' }
    $start = 'set -e; if ! systemctl is-active --quiet flight-provision; then mkdir -p uav; tar -xzf provision.tar.gz -C uav; sed -i "s/\r$//" uav/setup/versions.env; fi; bash uav/setup/flight-guest/provision.sh start'
    & ssh.exe -F $config wia3002-ubuntu $start
    if ($LASTEXITCODE) { throw 'Failed to start the guest installer.' }
    if ($Detach) { Write-Host 'The install continues in Ubuntu. Re-run with -Status to inspect.'; return }
    & ssh.exe -F $config wia3002-ubuntu 'bash uav/setup/flight-guest/provision.sh follow'
    if ($LASTEXITCODE) { throw 'Inspect ~/flight-install.log and re-run this installer to resume.' }
    Connect-FlightGuest -Config $config
    Write-Host 'Guest ready. Use Install-Ubuntu-Steps.cmd to install the project desktop launchers.'
} finally {
    Pop-Location
    $env:UAV_GUEST_HOME = $previousHome
    $env:UAV_GUEST_ROOT = $previousRoot
}
