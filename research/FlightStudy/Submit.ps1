[CmdletBinding()]
param([Parameter(Mandatory)][ValidatePattern('^[a-zA-Z0-9_-]+$')][string]$Study,
      [Parameter(Mandatory)][ValidatePattern('^[a-zA-Z0-9_-]+$')][string]$Batch,
      [Parameter(Mandatory)][string]$Cases,[switch]$Watch,[switch]$Approach,[switch]$VirtualGoal,
      [switch]$StartupRetry,[switch]$Platform,[switch]$Regression)
$ErrorActionPreference='Stop'
Set-StrictMode -Version Latest
$root=(Get-Item $PSScriptRoot).Parent.Parent.FullName
. (Join-Path $PSScriptRoot 'Host.ps1')
$hostPython=Get-FlightPython
$studyDir=Join-Path $PSScriptRoot "Runs\$Study"
$output=Join-Path $studyDir $Batch
if($Regression -and (!$Platform -or $Approach -or $VirtualGoal)){throw 'Regression requires the platform profile alone.'}
if($Approach -and $VirtualGoal){throw 'Choose one supplementary profile.'}
if($VirtualGoal){
    $parent=Join-Path $studyDir 'Guidance'
    New-Item -Type Directory -Path $parent -Force|Out-Null
    $output=Join-Path $parent $Batch
}
if($Approach){
    $parent=Join-Path $studyDir 'Transfer'
    New-Item -Type Directory -Path $parent -Force|Out-Null
    $output=Join-Path $parent $Batch
}
. (Join-Path $root 'setup/flight-guest/Guest.ps1')
$cross=Join-Path $root 'research/CrossSim'
$casesList=@($Cases.Split(','))
foreach($case in $casesList) {
    if($VirtualGoal -and $case -cmatch '^[a-z0-9_-]+\+APF-VG$'){continue}
    if($VirtualGoal -or $case -cnotmatch '^[a-z0-9_-]+\+(APF|PPO|PPO-v1)$'){throw "Unknown case $case"}
}
$files=@('Sim/observe.cc','Sim/pace.cc','Sim/harness.py','Sim/start.sh','Sim/feedback.py','Sim/local.xml','Sim/controller.py','Sim/batch.py','Sim/read_power.py')
$files=@($files|ForEach-Object {Join-Path $PSScriptRoot $_})
$files+=@('Guest/arena.py','Guest/contact_check.py','Policy/frozen.py','Policy/actor.json','Policy/layouts.json')|ForEach-Object {Join-Path $cross $_}
if($Platform){
    if ($Approach -or $VirtualGoal -or ($casesList -cmatch '\+PPO-v1$')) {throw 'Choose the paired Qingyun-2 profile only.'}
    $platformDir=Join-Path $root 'research/Platform'
    $files+=@('platform_model.py','qingyun2.json','airframe.py','mid360.cc','mid360_receiver.hh','sensor_link.py','build_platform.py') |
        ForEach-Object {Join-Path $platformDir $_}
    $files+=Join-Path $PSScriptRoot 'Sim/approach.py'
}
if ($casesList -cMatch '\+PPO$') {
    $files+=@((Join-Path $studyDir 'winner.json'),(Join-Path $studyDir 'actor_v2.json'))
}
foreach ($file in $files){if (!(Test-Path -LiteralPath $file)){throw "Missing $file"}}
New-Item -Type Directory -Path $output|Out-Null
if($VirtualGoal){
    $files=@($files|Where-Object {(Get-Item -LiteralPath $_).Name -notin 'feedback.py','harness.py','batch.py'})
    & $hostPython -B -I (Join-Path $PSScriptRoot 'Guidance/prepare.py') $output
    if($LASTEXITCODE){throw 'Unmatched simulator package for APF-VG'}
    $files+=@((Join-Path $PSScriptRoot 'Sim/approach.py'),(Join-Path $PSScriptRoot 'Guidance/detour.py'))
    $files+=@('feedback.py','harness.py','batch.py') | ForEach-Object {Join-Path $output $_}
    Write-Host 'APF-VG engineering demonstration. The registered APF results stay unchanged.'
}
if($Approach){
    $filter=Join-Path $PSScriptRoot 'Sim/approach.py'
    $original=Join-Path $PSScriptRoot 'Sim/feedback.py'
    $files=@($files|Where-Object {(Get-Item -LiteralPath $_).Name -ne 'feedback.py'})
    $modified=Join-Path $output 'feedback.py'
    $content=[IO.File]::ReadAllText($original)
    if(!$content.Contains('from controller import Tracker')){throw 'Unexpected feedback module'}
    [IO.File]::WriteAllText($modified,$content.Replace('from controller import Tracker','from approach import Tracker'),[Text.UTF8Encoding]::new($false))
    $files+=@($filter,$modified)
    Write-Host 'Additional approach-speed study. Outputs are kept separate.'
}
if($Regression){
    & $hostPython -B -I (Join-Path $platformDir 'regression_geometry.py') $output $Cases
    if($LASTEXITCODE){throw 'Regression geometry mismatch.'}
    $files=@($files|Where-Object {[IO.Path]::GetFileName($_) -notin 'layouts.json','frozen.py'})
    $files+=@((Join-Path $output 'frozen.py'),(Join-Path $output 'layouts.json'))
}
$stamp=Get-Date -Format 'MMddHHmmss'
$key=[guid]::NewGuid().ToString('N').Substring(0,5)
$dest="uav-nav-runtime/fst/$stamp-$key"
Set-Content (Join-Path $output 'guest-id.txt') -Value $dest -Encoding ascii
ConvertTo-Json -InputObject $casesList | Set-Content (Join-Path $output 'jobs.json') -Encoding utf8NoBOM
$files+=Join-Path $output 'jobs.json'
$bundle=Join-Path $output 'input.tar.gz'
$ta=@('-czf',$bundle)
foreach ($f in $files) {$ta+=@('-C',(Split-Path $f -Parent),(Split-Path $f -Leaf))}
& tar.exe @ta
if ($LASTEXITCODE){throw "Packaging failed"}
$config=Join-Path $output 'guest.conf'
Connect-FlightGuest -Config $config
Write-Host "Isolated session $dest"
& ssh.exe -F $config wia3002-ubuntu "umask 077 && mkdir -p uav-nav-runtime/fst && mkdir $dest"
if ($LASTEXITCODE){throw 'Could not reserve guest job'}
& scp.exe -F $config $bundle "wia3002-ubuntu:$dest/input.tar.gz"
if ($LASTEXITCODE){throw 'Could not copy project bundle to local guest'}
& ssh.exe -F $config wia3002-ubuntu "set -e; cd $dest; tar -mzxf input.tar.gz; sed -i 's/\r$//' start.sh"
if ($LASTEXITCODE){throw 'Could not prepare isolated simulation'}
if($Watch){
    $pythonView=$hostPython
    $viewer=Join-Path $PSScriptRoot 'Tools\watch.py'
    Start-Process -FilePath $pythonView -ArgumentList @('-B','-I',('"{0}"' -f $viewer),('"{0}"' -f $output),'--open') -WindowStyle Hidden -RedirectStandardOutput (Join-Path $output 'viewer.log') -RedirectStandardError (Join-Path $output 'viewer-errors.log')
}
& ssh.exe -F $config wia3002-ubuntu "set -e; cd $dest; PATH=/home/uav/uav-nav-runtime/python/bin:`$PATH flock -n ~/uav-nav-runtime/wia-flight-batch.lock python3 -B -u batch.py" 2>&1 | Tee-Object (Join-Path $output 'run.log')
$rc=$LASTEXITCODE
& scp.exe -F $config "wia3002-ubuntu:$dest/return.tar.gz" $output
if ($LASTEXITCODE){throw "Inspect $dest for diagnostic information"}
& $hostPython -B -I -S (Join-Path $PSScriptRoot 'Tools\unpack.py') $output
if ($LASTEXITCODE){throw "Unpacking failed. See $output"}
if ($rc) {
    if($rc -ne 2){throw "Acquisition stopped. See $output"}
    $argsReview=@($studyDir,$output)
    if(!$StartupRetry -and $Batch -ne 'single'){$argsReview+='--allow-startup-retry'}
    $review=@(& $hostPython -B -I (Join-Path $PSScriptRoot 'Tools\review_batch.py') @argsReview)
    if ($LASTEXITCODE){throw "Study needs review. See $output"}
    $review | ForEach-Object { Write-Host $_ }
    foreach($line in $review){
        if($line.StartsWith('AbortedStart=')){
            $job=$line.Substring('AbortedStart='.Length)
            $retryList=@($job.Split(','))
            if($StartupRetry -or $Batch -eq 'single' -or $retryList.Count -gt 2 -or
               @($retryList | Where-Object {$_ -cnotin $casesList}).Count){throw 'Unexpected startup retry.'}
            $retryName="startup-$(Get-Date -Format 'yyyyMMdd-HHmmss')-$([guid]::NewGuid().ToString('N').Substring(0,5))"
            Write-Host "Navigation did not start. Keeping $output and starting $job once in $retryName."
            & $PSCommandPath -Study $Study -Batch $retryName -Cases $job -Watch:$Watch -Approach:$Approach -VirtualGoal:$VirtualGoal -Platform:$Platform -Regression:$Regression -StartupRetry
        }
    }
}
Write-Host "Collected $($casesList.Count) simulation cases at $output"
