#Requires -Version 7.0
[CmdletBinding()]
param([switch]$Plan)
$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot 'Guest.ps1')
$runtime = Get-FlightGuestHome
if($runtime.Contains(',')){throw 'Use a guest folder without commas.'}
$qemu = Join-Path $runtime 'qemu\qemu-system-aarch64.exe'
$qemuImg = Join-Path $runtime 'qemu\qemu-img.exe'
$share = Join-Path $runtime 'qemu\share'
$disk = Join-Path $runtime 'ubuntu-windows.qcow2'
$kernel = Join-Path $runtime 'boot\Image'
$initrd = Join-Path $runtime 'boot\initrd.img'
$pidPath = Join-Path $runtime 'windows-guest-pid.txt'
$guestName = 'WIA3002 Ubuntu (Windows QEMU)'
$displayWidth = 1920
$displayHeight = 1080
$rootSpec = if($env:UAV_GUEST_ROOT){$env:UAV_GUEST_ROOT}else{'/dev/vda1'}
if($rootSpec -cnotmatch '^(/dev/vda[1-9][0-9]?|UUID=[a-fA-F0-9-]{36}|LABEL=[a-zA-Z0-9._-]{1,64})$'){
    throw 'Specify the root partition using UAV_GUEST_ROOT (device, UUID or LABEL).'
}
if($Plan){
    [ordered]@{cpu=8;memoryGiB=16;width=$displayWidth;height=$displayHeight;ssh='127.0.0.1:25196';
        kernel='boot/Image';initrd='boot/initrd.img';disk='ubuntu-windows.qcow2';root=$rootSpec} | ConvertTo-Json
    exit 0
}
. (Join-Path $PSScriptRoot '..\windows\demo\Qemu-Window.ps1')

if (Test-Path -LiteralPath $pidPath -PathType Leaf) {
    $guestPid = 0
    if ([int]::TryParse((Get-Content -LiteralPath $pidPath -Raw).Trim(), [ref]$guestPid)) {
        $guest = Get-Process -Id $guestPid -ErrorAction SilentlyContinue
        if ($guest -and $guest.Path -eq $qemu) {
            Set-QemuWindowSize -Guest $guest -Width $displayWidth -Height $displayHeight
            Write-Output "WIA3002 Ubuntu is already running (PID $guestPid)."
            exit 0
        }
    }
}
foreach ($file in $qemu, $qemuImg, $disk, $kernel, $initrd) {
    if (-not (Test-Path -LiteralPath $file -PathType Leaf)) { throw "Missing Ubuntu guest file $file" }
}
$details = & $qemuImg info --output=json $disk | ConvertFrom-Json
if ($LASTEXITCODE -ne 0 -or $details.format -ne 'qcow2' -or $details.'backing-filename') {
    throw 'Expected a standalone QCOW2 disk for the Windows Ubuntu guest.'
}

$stamp = Get-Date -Format 'yyyyMMdd-HHmmss-fff'
$append = "root=$rootSpec ro console=tty1 console=ttyAMA0 net.ifnames=0"
$net = 'user,model=virtio-net-pci,hostfwd=tcp:127.0.0.1:25196-:22'
$seed = Join-Path $runtime 'seed.raw'
if (Test-Path -LiteralPath $seed -PathType Leaf) {
    $net += ',mac=52:54:00:a8:16:01'
}
# Start-Process joins arguments into one command line, so quote each path and kernel parameter group.
$guestArgs = @(
    '-name', ('"' + $guestName + '"'), '-L', ('"' + $share + '"'),
    '-M', 'virt', '-cpu', 'max', '-accel', 'tcg,thread=multi', '-smp', '8', '-m', '16G',
    '-kernel', ('"' + $kernel + '"'), '-initrd', ('"' + $initrd + '"'), '-append', ('"' + $append + '"'),
    '-drive', ('"if=none,id=osdisk,format=qcow2,file=' + $disk + '"'), '-device', 'virtio-blk-pci,drive=osdisk',
    '-nic', $net,
    '-device', "virtio-gpu-pci,xres=$displayWidth,yres=$displayHeight", '-device', 'virtio-keyboard-pci', '-device', 'virtio-tablet-pci',
    '-display', 'gtk,show-tabs=on,zoom-to-fit=on', '-serial', ('"file:' + (Join-Path $runtime "ubuntu-serial-$stamp.log") + '"')
)
if (Test-Path -LiteralPath $seed -PathType Leaf) {
    $guestArgs += @('-drive', ('"if=none,id=cidata,format=raw,readonly=on,file=' + $seed + '"'),
                    '-device', 'virtio-blk-pci,drive=cidata')
}
$guest = Start-Process -FilePath $qemu -ArgumentList $guestArgs -WorkingDirectory $runtime -WindowStyle Normal -RedirectStandardOutput (Join-Path $runtime "qemu-stdout-$stamp.log") -RedirectStandardError (Join-Path $runtime "qemu-stderr-$stamp.log") -PassThru
if ($guest.WaitForExit(1500)) { throw "Ubuntu GUI exited while starting. See qemu-stderr-$stamp.log." }
$guest.Id | Set-Content -LiteralPath $pidPath
Set-QemuWindowSize -Guest $guest -Width $displayWidth -Height $displayHeight
Write-Output "Started WIA3002 Ubuntu GUI (PID $($guest.Id))."
