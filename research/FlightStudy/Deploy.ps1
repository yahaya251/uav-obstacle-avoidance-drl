[CmdletBinding()]
param([Parameter(Mandatory)][ValidatePattern('^[a-zA-Z0-9_-]+$')][string]$Study,
 [ValidateSet('demo','install','steps','check','package')][string]$Mode='demo')
$ErrorActionPreference='Stop'
Set-StrictMode -Version Latest
$root=(Get-Item $PSScriptRoot).Parent.Parent.FullName
$studyDir=Join-Path $PSScriptRoot "Runs\$Study"
. (Join-Path $root 'setup/flight-guest/Guest.ps1')
$cross=Join-Path $root 'research/CrossSim'
$stamp=Get-Date -Format 'MMddHHmmss'
$key=[guid]::NewGuid().ToString('N').Substring(0,5)
$dest="uav-nav-runtime/fst/gui-$stamp-$key"
$output=Join-Path $PSScriptRoot "Displays\guest-$stamp-$key"
New-Item -Type Directory -Path $output|Out-Null
Set-Content (Join-Path $output 'guest-id.txt') -Value $dest -Encoding ascii
$bundle=Join-Path $output 'package.tar.gz'
$ta=@('-czf',$bundle,'-C',$PSScriptRoot)
$ta+=@('Desktop/install.sh','Desktop/launch.sh','Desktop/session.sh','Desktop/readback.py','Desktop/reference.py','Display/show.py','Display/run.sh',
       'Guidance/prepare.py','Guidance/Plan.json','Guidance/review.py','Guidance/detour.py','Guidance/compare.html.in',
       'Display/compare.html.in','Display/Orbit.html.in','Tools/orbit.py','Sim/approach.py','Policy/select_model.py','Tools/publish.py','Tools/audit.py','Tools/effect.py',
       'Display/paint.cc','Display/monitor.py','Tools/feed.py','Sim/observe.cc','Sim/pace.cc','Sim/harness.py','Sim/start.sh','Sim/feedback.py',
       'Sim/controller.py','Sim/read_power.py','Sim/batch.py','Sim/local.xml',
       '-C',(Join-Path $root 'isaac_lab'),'escape_protocol.py',
       '-C',$studyDir,'study.json','Flight-3D.html','Isaac-All.html','pairs.json','Compare.html','actor_v2.json','winner.json','metrics.csv',
       '-C',(Join-Path $cross 'Guest'),'arena.py','contact_check.py','screen.py',
       '-C',(Join-Path $cross 'Policy'),'frozen.py','actor.json','layouts.json')
if(Test-Path -LiteralPath (Join-Path $studyDir 'Transfer/Compare.html')){
    $ta+=@('-C',$studyDir,'Transfer/Compare.html','Transfer/metrics.csv','Transfer/pairs.json')
}
if(Test-Path -LiteralPath (Join-Path $studyDir 'Guidance/Compare.html')){
    $ta+=@('-C',$studyDir,'Guidance/Compare.html','Guidance/metrics.csv','Guidance/pairs.json')
}
if(Test-Path -LiteralPath (Join-Path $studyDir 'Transfer/study.json')){
    $ta+=@('-C',$studyDir,'Transfer/study.json')
}
$config=Join-Path $output 'guest.conf'
if($Mode -eq 'package'){
    . (Join-Path $PSScriptRoot 'Tools/ViewerManifest.ps1')
    Get-ViewerManifest -Arguments $ta | Set-Content -LiteralPath (Join-Path $output 'expected.sha256') -Encoding ascii
    & tar.exe @ta
    if($LASTEXITCODE){throw 'Packaging failed'}
    Write-Host "Offline package prepared at $bundle"
    return
}
Connect-FlightGuest -Config $config
if($Mode -eq 'demo'){
    . (Join-Path $PSScriptRoot 'Tools/ViewerManifest.ps1')
    if(Test-ViewerReuse -Arguments $ta -Config $config -LogDir $output){return}
    Write-Host 'The installed viewer differs from this study. Preparing a fresh deployment.'
}
& tar.exe @ta
if ($LASTEXITCODE){throw "Packaging failed"}
Write-Host "Local flight viewer $dest"
& ssh.exe -F $config wia3002-ubuntu "umask 077 && mkdir -p uav-nav-runtime/fst && mkdir $dest"
if ($LASTEXITCODE){throw 'Could not allocate viewer folder'}
& scp.exe -F $config $bundle "wia3002-ubuntu:$dest/package.tar.gz"
if ($LASTEXITCODE){throw 'Guest copy failed'}
& ssh.exe -F $config wia3002-ubuntu "set -e; cd $dest; tar -mzxf package.tar.gz; sed -i 's/\r$//' Desktop/*.sh Sim/*.sh Display/*.sh; cp -p pairs.json screen.py arena.py Display/; cp -p escape_protocol.py Tools/; mkdir -p CrossSim; ln -s ../Sim CrossSim/Policy;  cp -p arena.py contact_check.py layouts.json frozen.py actor.json actor_v2.json winner.json Sim/; bash Desktop/install.sh $Mode" 2>&1 | Tee-Object (Join-Path $output 'deploy.log')
if ($LASTEXITCODE){throw "Inspect $output\deploy.log"}
if ($Mode -eq "check") {Write-Host "Verified the guest package without installing any desktop shortcuts."}
else {Write-Host "Deployed the verified comparison and desktop actions to this project guest."}
