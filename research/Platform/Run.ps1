#Requires -Version 7.0
[CmdletBinding()]
param(
    [ValidateSet('Replay','Check','Steps','CPU','Isaac','Demo','Gazebo','Audit','Train','Full','Environment','Desktop','Records','Exhibit','WindowsDemo','WindowsSteps','IsaacReview','Install','Live')]
    [string]$Mode='Replay',
    [ValidatePattern('^[a-zA-Z0-9][a-zA-Z0-9_-]{0,45}$')][string]$Run,
    [ValidatePattern('^[a-z0-9_-]+\+(APF|PPO)$')][string]$Case='single_obstacle-50001+PPO',
    [switch]$Plan, [switch]$NonInteractive, [switch]$Headless, [switch]$Offline
)
$ErrorActionPreference='Stop'
Set-StrictMode -Version Latest
$project=[IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..\..'))
$studyRoot=Join-Path $project 'research\FlightStudy'
$here=$PSScriptRoot
$pySource=Join-Path $here 'Fixtures'
$priorSource=Join-Path $studyRoot 'Fixtures'
$stored=Join-Path $pySource 'Review.html'
$tasks=@('Replay','Check','Environment','CPU','Isaac','Demo','Gazebo','Audit','Train','Full')
$notes=@(
 'Play all six recorded scenes in a browser',
 'Check the saved comparison and configuration',
 'Check Python, Isaac Lab and the local guest configuration',
 'Run the independent fixed-height CPU reference',
 'Run 318 Isaac Lab episodes on the GPU',
 'Show the six-scene Isaac Lab comparison in a loop',
 'Capture 18 local PX4 SITL flights in the Ubuntu simulation guest',
 'Validate logs and open the new comparison',
 'Train three PPO seeds and select on validation data only',
 'Run checks, CPU, Isaac Lab, the display test, Gazebo and the audit'
)
$tag=if($Run){$Run}else{'qy-'+(Get-Date -Format 'yyyyMMdd-HHmmss')+'-'+[guid]::NewGuid().ToString('N').Substring(0,4)}
$data=Join-Path $studyRoot "Runs\$tag"
$old=Join-Path $studyRoot "Runs\$tag-prior"
$layouts=@('open-50000','single_obstacle-50001','corridor-50003','staggered-50012','u_trap-50004','u_trap-50009')
$jobs=@(foreach($key in $layouts){"$key+APF";"$key+PPO"})
$newJobs=@(foreach($key in $layouts){"$key+PPO"})
if($PSBoundParameters.ContainsKey('Case') -and $Mode -ne 'Live'){throw 'Use -Case only with -Mode Live.'}
if($Mode -eq 'Live' -and $Case -cnotin $jobs){throw "Choose one of the 12 registered simulation cases: $jobs"}
if($tag -match '^(con|prn|aux|nul|com[1-9]|lpt[1-9])$'){throw 'Reserved run name.'}
$steps=if($Mode -eq 'WindowsSteps'){@(1,2,4,5,6,9)}else{@(1..10)}
. (Join-Path $studyRoot 'Host.ps1')
function Show-PlatformMenu {
    Write-Host "Qingyun-2 / Mid-360   |   Simulation only   |   Run $tag"
    for($i=0;$i -lt $tasks.Count;$i++){
        if(($i+1) -notin $steps){continue}
        Write-Host ('{0:00}  {1,-12} {2}' -f ($i+1),$tasks[$i],$notes[$i])
    }
    if($Mode -eq 'WindowsSteps'){
        Write-Host 'Windows only. Run 04 and 05 with the same ID. Step 06 opens the live display.'
    }else{
        Write-Host 'For a new campaign, use 10 or run 04, 05, 07 and 08 with the same run ID.'
    }
    Write-Host 'Step 09 is optional. Run it before 04 to use a newly trained actor.'
}
if($Plan){
    Show-PlatformMenu
    Write-Host "Selected mode $Mode. No launch, download, training or flight."
    return
}
if($Offline -and $Mode -notin 'Replay','Steps','WindowsSteps','Check','CPU','Audit','Records','Exhibit','WindowsDemo','IsaacReview'){
    throw 'Offline supports Replay, Check, CPU, Records and Audit. For new simulation use a configured host without -Offline.'
}
if($Mode -in 'Steps','WindowsSteps'){
    Show-PlatformMenu
    if($NonInteractive){return}
    while($true){
        $answer=Read-Host 'Step number or Q to quit'
        if($answer -ieq 'Q'){return}
        if($answer -notmatch '^(0?[1-9]|10)$' -or [int]$answer -notin $steps){continue}
        try {
            if([int]$answer -eq 1 -and !(Test-Path -LiteralPath (Join-Path $data 'review/Review.html'))){
                & $PSCommandPath -Mode Replay -Headless:$Headless -Offline:$Offline
            }else{
                & $PSCommandPath -Mode $tasks[[int]$answer-1] -Run $tag -Headless:$Headless -Offline:$Offline
            }
        }
        catch {Write-Warning $_.Exception.Message}
        Show-PlatformMenu
    }
}
$interactive=!$Headless -and !$NonInteractive
function Show-PlatformPage([string]$File) {
    if(!(Test-Path -LiteralPath $File -PathType Leaf)){throw "Missing page $File. Run Audit on the completed campaign first."}
    $link=$File
    if($Mode -eq 'IsaacReview'){
        $link=([uri]$File).AbsoluteUri+'#track=isaac&layout=single_obstacle-50001&method=PPO'
    }
    Write-Host "Review: $link"
    if($interactive){Start-Process -FilePath $link}
}
if($Mode -in 'Replay','IsaacReview','Exhibit','WindowsDemo'){
    if($Run){
        Show-PlatformPage (Join-Path $data 'review/Review.html')
    }else{Show-PlatformPage $stored}
    if(!$interactive -or $Offline -or $Mode -in 'Replay','IsaacReview'){return}
    & $PSCommandPath -Mode Demo -Run $tag
    if($Mode -eq 'Exhibit'){
        if($Run){& $PSCommandPath -Mode Desktop -Run $tag}else{& $PSCommandPath -Mode Desktop}
    }
    return
}
if($Mode -in 'Desktop','Install'){
    $package=@{}
    if($Run){$package.Run=$tag}
    & (Join-Path $here 'Install-Replay.ps1') -Play:($interactive -and $Mode -eq 'Desktop') @package
    return
}
if(!$Run -and $Mode -eq 'Audit'){throw 'Specify the completed campaign with -Run NAME.'}
$py=Get-FlightPython
function Invoke-PlatformPython([string]$Name,[string[]]$Options) {
    & $py -B -I (Join-Path $here $Name) @Options
    if($LASTEXITCODE){throw "$Name failed. Retain the output for review."}
}
function Test-PlatformEvidence {
    Invoke-PlatformPython 'test_platform.py' @()
    Invoke-PlatformPython 'render.py' @('--check')
    Invoke-PlatformPython 'proximity.py' @('--check')
}
if($Mode -eq 'Records'){
    $base=if($Run){$data}else{$pySource}
    if(!$Run){Test-PlatformEvidence}
    $catalog=Join-Path $studyRoot 'Tools\catalog.py'
    $options=@('-B','-I',$catalog,$base)
    & $py @options --check
    if($LASTEXITCODE){throw 'The selected record set did not pass verification.'}
    if(!$NonInteractive -and !$Headless){
        $logs=Join-Path $studyRoot 'Logs'
        $null=New-Item -ItemType Directory -Path $logs -Force
        $err=Join-Path $logs ('review-'+[guid]::NewGuid().ToString('N')+'.log')
        $launch=@($options|ForEach-Object {'"'+$_+'"'})
        $proc=Start-Process -FilePath $py -ArgumentList $launch -WindowStyle Hidden -WorkingDirectory $project -RedirectStandardError $err -PassThru
        if($proc.WaitForExit(1800) -and $proc.ExitCode){throw "Record viewer stopped. See $err"}
        Write-Host 'Opened the local flight index. Private notes stay in the ignored Review directory.'
    }
    return
}
if($Mode -eq 'Check'){Test-PlatformEvidence;return}
if($Mode -eq 'Environment'){
    & $py -I -B -c 'import numpy,pyulog; print("Host numerical packages available")'
    if($LASTEXITCODE){throw 'Install the flight extra in the host Python environment.'}
    $ip=Get-FlightPython -Isaac
    & $ip -I -B -c 'from importlib.metadata import version; import torch; print("Isaac Lab",version("isaaclab"),"Isaac Sim",version("isaacsim"),"GPU",torch.cuda.get_device_name(0))'
    if($LASTEXITCODE){throw 'Check the Isaac Lab environment and CUDA driver.'}
    . (Join-Path $project 'setup\flight-guest\Guest.ps1')
    $null=Get-FlightGuestConfig
    Write-Host 'Pinned guest configuration present. No vehicle, SSH or simulation session was opened.'
    return
}
if($Mode -eq 'Full'){
    if((Test-Path -LiteralPath $data) -or (Test-Path -LiteralPath $old)){throw 'Full requires an unused run ID.'}
    foreach($task in 'Check','Environment','CPU','Isaac','Demo','Gazebo','Audit'){
        Write-Host "Starting $task / $tag"
        & $PSCommandPath -Mode $task -Run $tag -NonInteractive:$NonInteractive -Headless:($Headless -or $task -eq 'Demo')
    }
    Write-Host "Completed fresh campaign $tag. Earlier captures are unchanged."
    if($interactive){
        & $PSCommandPath -Mode Demo -Run $tag
        & $PSCommandPath -Mode Desktop -Run $tag
    }
    return
}
function Initialize-PlatformStudy([string]$Folder,[string]$Source) {
    if(!(Test-Path -LiteralPath $Folder)){
        New-Item -ItemType Directory -Path $Folder | Out-Null
        foreach($file in 'winner.json','actor_v2.json'){Copy-Item -LiteralPath (Join-Path $Source $file) -Destination $Folder}
    }
    $m=Get-Content -LiteralPath (Join-Path $Folder 'winner.json') -Raw | ConvertFrom-Json
    if((Get-FileHash -LiteralPath (Join-Path $Folder 'actor_v2.json')).Hash -ne $m.actor_sha256){throw 'Actor digest mismatch'}
    if($Source -eq $pySource){
        if($m.platform_sha256 -ne (Get-FileHash -LiteralPath (Join-Path $here 'qingyun2.json')).Hash){throw 'Different profile'}
    }elseif($m.actor_sha256 -ne (Get-FileHash -LiteralPath (Join-Path $Source 'actor_v2.json')).Hash){throw 'Different prior actor'}
}
# Use a separate Kit data directory for the graphical timeline. The worker
# streams Kit output until the simulator exits, so its PID identifies the session.
function Test-DisplayIdentity([string]$Directory,[string]$Digest) {
    $meta=Get-Content -LiteralPath (Join-Path $Directory 'manifest.json') -Raw|ConvertFrom-Json
    $current=(Get-FileHash -LiteralPath (Join-Path $here 'qingyun2.json')).Hash
    if($meta.headless -or $meta.status -ne 'running' -or $meta.checkpoint_sha256 -ne $Digest -or
       $meta.vehicle -ne 'Qingyun-2' -or $meta.platform_sha256 -ne $current){
        throw "Unexpected display identity. Inspect $Directory."
    }
    $state=Get-Content -LiteralPath (Join-Path $Directory 'latest.json') -Raw|ConvertFrom-Json
    if($state.layout_id -notin $layouts){throw 'Unknown scene in active viewer.'}
}
function Show-PlatformLoop([string]$Requested, [string]$Source) {
    $logs=Join-Path $studyRoot 'Logs'
    $null=New-Item -ItemType Directory -Path $logs -Force
    $session=Join-Path $logs 'qingyun-window.json'
    $lock=Join-Path $logs 'qingyun-window.lock'
    try{$gate=[IO.File]::Open($lock,'OpenOrCreate','ReadWrite','None')}
    catch{throw 'Another launch is checking the Isaac Lab display. Wait for it to finish.'}
    try{
        $expected=if(Test-Path -LiteralPath $Requested){$Requested}else{$Source}
        $digest=(Get-FileHash -LiteralPath (Join-Path $expected 'actor_v2.json')).Hash
        $winner=Get-Content -LiteralPath (Join-Path $expected 'winner.json') -Raw|ConvertFrom-Json
        if($winner.actor_sha256 -ne $digest -or $winner.platform_sha256 -ne (Get-FileHash -LiteralPath (Join-Path $here 'qingyun2.json')).Hash){throw 'Actor or platform mismatch.'}
        if(Test-Path -LiteralPath $session){
            $prior=Get-Content -LiteralPath $session -Raw | ConvertFrom-Json
            $active=Get-Process -Id $prior.worker -ErrorAction SilentlyContinue
            if($active -and ($active.StartTime.ToUniversalTime().Ticks.ToString() -eq $prior.start)){
                if($digest -ne $prior.actor){throw 'Another policy is on display. Close its Kit window before changing the actor.'}
                if($prior.run -notmatch '^[a-zA-Z0-9][a-zA-Z0-9_-]{0,45}$' -or $prior.label -notmatch '^display-[0-9a-f]{7}$'){
                    throw 'Unexpected display session path.'
                }
                Test-DisplayIdentity (Join-Path $studyRoot "Runs/$($prior.run)/$($prior.label)") $digest
                Write-Host "Reusing the open Isaac Lab display for this actor. Session $($prior.run) / $($prior.label)."
                Write-Host 'Select the existing Kit window. If it is paused, press Space.'
                return
            }
        }
        Initialize-PlatformStudy $Requested $Source
        . (Join-Path $project 'research\Final\Isaac\Runtime.ps1')
        $ip=Get-FlightPython -Isaac
        $worker=Join-Path $project 'isaac_lab\windows_process.py'
        $display='display-'+[guid]::NewGuid().ToString('N').Substring(0,7)
        $directory=Join-Path $Requested $display
        $entry=Join-Path $studyRoot 'Policy\demo.py'
        $launch=@('-B','-u',$worker,$entry,'--study',$Requested,'--output',$directory,'--qingyun')
        $quoted=@($launch | ForEach-Object {'"'+$_+'"'})
        $kit=if($env:UAV_QINGYUN_VIEW_ROOT){$env:UAV_QINGYUN_VIEW_ROOT}else{Join-Path $project '.windows\kit-view'}
        $log=Join-Path $Requested "$display.log"
        $err=Join-Path $Requested "$display-errors.log"
        $saved=$env:UAV_ISAAC_PORTABLE_ROOT
        try{
            $env:UAV_ISAAC_PORTABLE_ROOT=$kit
            $proc=Start-Process -FilePath $ip -ArgumentList $quoted -WindowStyle Hidden -WorkingDirectory $project -RedirectStandardOutput $log -RedirectStandardError $err -PassThru
        }finally{$env:UAV_ISAAC_PORTABLE_ROOT=$saved}
        $start=$proc.StartTime.ToUniversalTime().Ticks.ToString()
        [ordered]@{worker=$proc.Id;start=$start;actor=$digest;run=$tag;label=$display} |
            ConvertTo-Json | Set-Content -LiteralPath $session -Encoding utf8
        $deadline=[DateTime]::UtcNow.AddMinutes(4)
        $last=Join-Path $directory 'latest.json'
        do {
            if($proc.WaitForExit(500)){throw "Isaac Lab stopped during startup. See $log and $err"}
            if([DateTime]::UtcNow -gt $deadline){throw "The display has not reported motion. Check $log before opening another session."}
            if(Test-Path -LiteralPath $last){
                $state=Get-Content -LiteralPath $last -Raw|ConvertFrom-Json
                if('APF' -in $state.moved -and 'PPO' -in $state.moved){break}
            }
        }while($true)
        Test-DisplayIdentity $directory $digest
        Write-Host "Live Isaac Lab display ready. Session $tag / $display. Press Space to pause or resume."
    }finally{$gate.Dispose()}
}
if($Mode -eq 'Demo' -and !$Headless -and !$NonInteractive){
    Show-PlatformLoop $data $pySource
    return
}
if($Mode -ne 'Train' -and $Mode -ne 'Audit'){Initialize-PlatformStudy $data $pySource}
Write-Host "Session $tag. Results in $data"
if($Mode -eq 'CPU'){
    Invoke-PlatformPython 'cpu.py' @('--study',$data,'--output',(Join-Path $data 'cpu.json'))
    return
}
if($Mode -in 'Train','Isaac','Demo'){
    . (Join-Path $project 'research\Final\Isaac\Runtime.ps1')
    $ip=Get-FlightPython -Isaac
    $worker=Join-Path $project 'isaac_lab\windows_process.py'
    function Invoke-PlatformKit([string]$Script,[string[]]$Options,[string]$Label) {
        $log=Join-Path $data "$Label.log"
        if(Test-Path -LiteralPath $log){throw "Refusing to overwrite $log"}
        & $ip -B -u $worker $Script @Options 2>&1 | Tee-Object -FilePath $log
        if($LASTEXITCODE){throw "Kit stopped. See $log"}
    }
    if($Mode -eq 'Train'){
        if(Test-Path -LiteralPath $data){throw 'Training requires a new run ID.'}
        New-Item -ItemType Directory -Path $data | Out-Null
        foreach($seed in 7,17,27){
            Invoke-PlatformKit (Join-Path $studyRoot 'Policy\train.py') @('--output',(Join-Path $data "seed$seed"),'--seed',"$seed",'--qingyun') "train$seed"
        }
        & $ip -B -I (Join-Path $studyRoot 'Policy\select_model.py') $data --qingyun
        if($LASTEXITCODE){throw 'Selection failed.'}
    }elseif($Mode -eq 'Isaac'){
        Invoke-PlatformKit (Join-Path $here 'evaluate.py') @('--study',$data,'--output',(Join-Path $data 'isaac')) 'isaac'
        if(!(Test-Path -LiteralPath (Join-Path $data 'isaac\manifest.json'))){throw 'Missing validation manifest'}
    }else{
        $display='display-'+[guid]::NewGuid().ToString('N').Substring(0,7)
        $directory=Join-Path $data $display
        $entry=Join-Path $studyRoot 'Policy\demo.py'
        $options=@('--study',$data,'--output',$directory,'--qingyun')
        Invoke-PlatformKit $entry ($options+@('--headless','--cycles','6')) $display
        & $py -I -B $entry --study $data --audit $directory --qingyun
        if($LASTEXITCODE){throw 'Display validation failed.'}
    }
    return
}
if($Mode -eq 'Live'){
    $single=Join-Path $data 'single'
    if(Test-Path -LiteralPath $single){throw 'This diagnostic already has a capture. Use a new ID.'}
    & (Join-Path $studyRoot 'Submit.ps1') -Study $tag -Batch single -Cases $Case -Platform -Watch:$interactive
    Invoke-PlatformPython 'diagnostic.py' @('--study',$data,'--case',$Case)
    return
}
if($Mode -eq 'Gazebo'){
    Initialize-PlatformStudy $old $priorSource
    $submit=Join-Path $studyRoot 'Submit.ps1'
    $observe=!$Headless -and !$NonInteractive
    foreach($folder in @((Join-Path $old 'baseline'),(Join-Path $data 'retrained'))){
        if(Test-Path -LiteralPath $folder){throw 'A flight capture already exists. Keep it for review and choose a new run ID.'}
    }
    & $submit -Study "$tag-prior" -Batch baseline -Cases ($jobs -join ',') -Platform -Watch:$observe
    & $submit -Study $tag -Batch retrained -Cases ($newJobs -join ',') -Platform -Watch:$observe
    Write-Host 'Raw logs returned from the local simulation guest.'
    return
}
if($Mode -eq 'Audit'){
    $review=Join-Path $data 'review'
    $summary=Join-Path $data 'comparison.json'
    $options=@('--study',$data,'--isaac',(Join-Path $data 'isaac'),'--cpu',(Join-Path $data 'cpu.json'),
        '--frozen',(Join-Path $old 'baseline'),'--current',(Join-Path $data 'retrained'),'--output',$summary)
    if(Test-Path -LiteralPath $summary){$options+='--check'}
    Invoke-PlatformPython 'study.py' $options
    $options=@('--study',$data,'--data',$summary,'--output',$review)
    if(!(Test-Path -LiteralPath $review)){Invoke-PlatformPython 'render.py' $options}
    Invoke-PlatformPython 'render.py' ($options+@('--check'))
    $distances=Join-Path $review 'proximity.csv'
    $options=@('--first',$summary,'--output',$distances)
    if(!(Test-Path -LiteralPath $distances)){Invoke-PlatformPython 'proximity.py' $options}
    Invoke-PlatformPython 'proximity.py' ($options+@('--check'))
    Show-PlatformPage (Join-Path $review 'Review.html')
}
