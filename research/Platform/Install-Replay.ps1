#Requires -Version 7.0
[CmdletBinding()]
param([ValidatePattern('^[a-zA-Z0-9][a-zA-Z0-9_-]{0,45}$')][string]$Run,
      [switch]$Play, [switch]$Plan, [switch]$NonInteractive)
$ErrorActionPreference='Stop'
$top=[IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..\..'))
. (Join-Path $top 'research\FlightStudy\Host.ps1')
. (Join-Path $top 'setup\flight-guest\Guest.ps1')
if($Plan){Write-Host 'Install the two Qingyun-2 replay shortcuts in the managed Ubuntu desktop. No flight commands.';return}
$id=[guid]::NewGuid().ToString('N').Substring(0,10)
$temp=Join-Path $top "research\FlightStudy\Runs\gui-qy-$id"
$remote="uav-nav-runtime/fst/gui-qy-$id"
$py=Get-FlightPython
$bundle=Join-Path $temp 'display.tar.gz'
$config=Join-Path $temp 'guest.conf'
$options=@()
if($Run){
    $base=Join-Path $top "research/FlightStudy/Runs/$Run"
    $page=Join-Path $base 'review/Review.html'
    if(!(Test-Path -LiteralPath $page -PathType Leaf)){throw 'Audit the selected campaign before installing its replay.'}
    $options=@('--page',$page,'--study',$base)
    Write-Host "Selected navigation records from $Run."
}else{
    Write-Host 'Selected the first Gazebo round from the release.'
}
New-Item -ItemType Directory -Path $temp | Out-Null
& $py -B -I (Join-Path $PSScriptRoot 'guest_display.py') --output $bundle @options
if($LASTEXITCODE){throw 'Cannot build the checked display.'}
Connect-FlightGuest -Config $config
& ssh.exe -F $config wia3002-ubuntu "umask 077 && mkdir -p uav-nav-runtime/fst && mkdir $remote"
if($LASTEXITCODE){throw 'Failed to reserve the isolated display.'}
& scp.exe -q -F $config $bundle "wia3002-ubuntu:$remote/display.tar.gz"
if($LASTEXITCODE){throw 'Could not copy the display package to the local guest.'}
& ssh.exe -F $config wia3002-ubuntu "set -e; cd $remote; tar -mzxf display.tar.gz; bash Display/desktop.sh install"
if($LASTEXITCODE){throw 'Desktop installation failed.'}
if($Play -and !$NonInteractive){
    & ssh.exe -F $config wia3002-ubuntu "cd $remote && bash Display/desktop.sh play"
    if($LASTEXITCODE){throw 'The Gazebo display did not confirm readiness.'}
}
Write-Host "Desktop recording package: $remote"
