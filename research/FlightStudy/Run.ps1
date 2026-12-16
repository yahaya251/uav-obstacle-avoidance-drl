[CmdletBinding()]
param(
    [ValidateSet('Demo','Steps','WindowsDemo','WindowsSteps','Full','Test','Check','Install','Isaac','View','Live','Gazebo','Log','Transfer','AllLab','TrainingStudy','VirtualGoal','Orbit','Holdout')]
    [string]$Workflow='Demo',
    [Parameter(Position=0)][Alias('Step')][string]$Stage='',
    [ValidatePattern('^[a-zA-Z0-9_-]+$')][string]$Study='',
    [ValidatePattern('^[a-z0-9_-]+\+(APF|PPO|PPO-v1|APF-VG)$')][string]$Case='u_trap-50009+PPO',
    [switch]$Offline,[switch]$NonInteractive,[switch]$UseExistingResults,[switch]$Train,[switch]$Show,[switch]$MainOnly,[switch]$Approach,[switch]$Resume
)
$ErrorActionPreference='Stop'
Set-StrictMode -Version Latest
$base=$PSScriptRoot
$root=(Get-Item -LiteralPath $base).Parent.Parent.FullName
. (Join-Path $base 'Host.ps1')
$py=Get-FlightPython -Optional
$published='study01'
foreach($sub in 'Runs','Displays','Logs','Review'){
    New-Item -Path (Join-Path $base $sub) -ItemType Directory -Force | Out-Null
}
$latest=Join-Path $base 'Logs\active-study.txt'
$env:PYTHONDONTWRITEBYTECODE='1'
$env:PYTHONUTF8='1'
$script:run=if ($Study) {$Study} else {$published}
$script:cases=@('open-50000','single_obstacle-50001','corridor-50003','staggered-50012','u_trap-50004','u_trap-50009')
$script:checked=@{}
function Get-StudyFolder {Join-Path $base "Runs\$script:run"}
function Get-RunToken {('{0}-{1}' -f (Get-Date -Format 'yyyyMMdd-HHmmss'),[guid]::NewGuid().ToString('N').Substring(0,5))}
function Invoke-LocalTool([string]$FileName,[string[]]$Options){
    if (!$py) { $py=Get-FlightPython }
    & $py -B -I (Join-Path $base "Tools\$FileName") (Get-StudyFolder) @Options
    if($LASTEXITCODE){throw "$FileName stopped. Review the first error. Input records retained."}
}
function Open-StudyItem([string]$Target){
    if(!(Test-Path -LiteralPath $Target)){throw "Missing $Target"}
    Start-Process -FilePath $Target
}
function Initialize-Replay {
    if($script:run -ne $published){return}
    if(!$py){$py=Get-FlightPython}
    & $py -I -B (Join-Path $base 'Tools\replay.py')
    if($LASTEXITCODE){throw 'Recorded data verification failed.'}
}
function Test-Study {
    $dir=Get-StudyFolder
    if($script:checked.ContainsKey($dir)){return}
    Initialize-Replay
    Invoke-LocalTool 'verify_lab.py' @()
    if($script:run -ne $published){Invoke-LocalTool 'audit.py' @('--check')}
    Invoke-LocalTool 'verify_view.py' @()
    Invoke-LocalTool 'all_lab.py' @('--check')
    if(Test-Path -LiteralPath (Join-Path $dir 'Transfer/study.json')){
        if($script:run -ne $published){Invoke-LocalTool 'audit.py' @('--check','--transfer')}
        Invoke-LocalTool 'verify_view.py' @('--transfer')
    }
    if($script:run -ne $published -and (Test-Path -LiteralPath (Join-Path $dir 'Guidance/study.json'))){
        Invoke-LocalTool '..\Guidance\review.py' @('--check')
    }
    if($script:run -ne $published -and (Test-Path -LiteralPath (Join-Path $dir 'Ablation/summary.json'))){
        & (Join-Path $base 'Ablation\Run.ps1') -Study $script:run -VerifyOnly
    }
    if($script:run -ne $published -and (Test-Path -LiteralPath (Join-Path $dir 'Replication/summary.json'))){
        & (Join-Path $base 'Replication\Run.ps1') -Study $script:run -VerifyOnly
    }
    Invoke-LocalTool 'orbit.py' @('--check')
    Invoke-LocalTool 'filter_test.py' @()
    Invoke-LocalTool 'catalog.py' @('--check')
    $script:checked[$dir]=$true
    Write-Host "Offline validation complete for $script:run"
}
function Confirm-Study {
    Test-Study
    if($script:run -eq $published){Write-Host 'Replay assets checked. No new capture or training took place.'}
}
function Set-ActiveStudy {
    Set-Content -LiteralPath $latest -Value $script:run -Encoding ascii
    Write-Host "Active acquisition $script:run"
}
function Resume-Study {
    if($Study){$script:run=$Study}
    elseif(Test-Path -LiteralPath $latest){
        $name=(Get-Content -LiteralPath $latest -Raw).Trim()
        if($name -cnotmatch '^[a-zA-Z0-9_-]+$'){throw 'Invalid study marker'}
        $script:run=$name
    }
}
function Assert-StudySource([bool]$LocalTraining) {
    $dir=Get-StudyFolder
    if(!(Test-Path -LiteralPath $dir -PathType Container)){
        if($Resume){throw 'No study to resume. Remove -Resume for a first run.'}
        return
    }
    if(!(Get-ChildItem -LiteralPath $dir -Force | Select-Object -First 1)){return}
    if($Workflow -in 'Full','Test' -and !$Resume){
        throw 'Study folder already contains data. Use a new name, -UseExistingResults or -Resume with the original workflow.'
    }
    $winner=Join-Path $dir 'winner.json'
    if(Test-Path -LiteralPath $winner -PathType Leaf){
        $info=Get-Content -LiteralPath $winner -Raw | ConvertFrom-Json
        $trained=$info.PSObject.Properties.Name -contains 'scores'
        if($trained -ne $LocalTraining){
            throw 'This study uses a different actor source. Resume with the original workflow or choose a new name.'
        }
    }elseif(!$LocalTraining -or !(Test-Path -LiteralPath (Join-Path $dir 'seed7/training.json'))){
        throw 'Unrecognized or incomplete study. Preserve this folder and choose a new study name.'
    }
}
function New-Study([switch]$ReuseActor) {
    if(!$Study){$script:run="run-$(Get-RunToken)"}
    if($script:run -eq $published){throw 'The verified study is immutable. Use a different name.'}
    if($Workflow -in 'Steps','WindowsSteps'){Assert-StudySource (!$ReuseActor)}
    $dir=Get-StudyFolder
    if(!(Test-Path -LiteralPath $dir)){
        New-Item -ItemType Directory -Path $dir|Out-Null
    }
    if($ReuseActor -and !(Get-ChildItem -LiteralPath $dir -Force | Select-Object -First 1)){
        if(!$py){$py=Get-FlightPython}
        & $py -B -I (Join-Path $base 'Tools\replay.py') --inputs-only $dir
        if($LASTEXITCODE){throw 'Could not verify the selected actor and evaluation inputs.'}
    } elseif(Test-Path -LiteralPath (Join-Path $dir study.json)){
        throw "Study $script:run is complete. Use -UseExistingResults or choose a new study."
    }
    Set-ActiveStudy
}
function Restore-StudyViews {
    $dir=Get-StudyFolder
    if($script:run -ne $published -and !$UseExistingResults){
        if(!(Test-Path -LiteralPath (Join-Path $dir 'study.json'))){throw 'Complete stage 04 before building the comparison.'}
        Invoke-LocalTool 'verify_lab.py' @()
        $options=@()
        if(Test-Path -LiteralPath (Join-Path $dir 'Transfer/study.json')){$options=@('--transfer')}
        # publish checks the raw captures against the frozen study before writing views.
        Invoke-LocalTool 'publish.py' $options
        if(Test-Path -LiteralPath (Join-Path $dir 'Guidance/study.json')){
            Invoke-LocalTool '..\Guidance\review.py' @('--build')
        }
        Invoke-LocalTool 'orbit.py' @()
        $script:checked.Clear()
    }
    Test-Study
    Write-Host $dir
}
function Invoke-Training {
    $dir=Get-StudyFolder
    . (Join-Path $base '..\Final\Isaac\Runtime.ps1')
    $labpy=Get-FlightPython -Isaac
    & (Join-Path $base 'Train.ps1') -Study $script:run
    if(!(Test-Path -LiteralPath (Join-Path $dir 'winner.json'))){
        & $labpy -B -u (Join-Path $root 'isaac_lab\windows_process.py') (Join-Path $base 'Policy\select_model.py') $dir 2>&1|Tee-Object (Join-Path $dir 'selection.log')
        if($LASTEXITCODE){throw 'Training selection failed.'}
    }
}
function Invoke-LabEvaluation {
    if($script:run -eq $published){Test-Study;return}
    $labpy=Get-FlightPython -Isaac -Optional
    $dir=Get-StudyFolder
    if(!(Test-Path -LiteralPath (Join-Path $dir 'winner.json'))){throw 'Train an actor first.'}
    if(!(Test-Path -LiteralPath (Join-Path $dir 'isaac\manifest.json'))){
        . (Join-Path $base '..\Final\Isaac\Runtime.ps1')
        & $labpy -B -u (Join-Path $root 'isaac_lab\windows_process.py') (Join-Path $base 'Policy\evaluate.py') $dir 2>&1|Tee-Object (Join-Path $dir 'lab-test.log')
        if($LASTEXITCODE){throw "Isaac Lab stopped. Review $dir"}
    }
    & (Join-Path $base 'Sensitivity.ps1') -Study $script:run
    Invoke-LocalTool 'verify_lab.py' @()
    Invoke-LocalTool 'all_lab.py' @()
}
function Invoke-GazeboTest {
    $dir=Get-StudyFolder
    if($script:run -eq $published -or (Test-Path -LiteralPath (Join-Path $dir 'study.json'))){Test-Study;return}
    Invoke-LocalTool 'verify_lab.py' @()
    $remaining=@(Invoke-LocalTool 'accept.py' @('--missing')|Where-Object {$_})
    if($remaining.Count){
        $batch="flight-$(Get-RunToken)"
        Write-Host "Running $($remaining[0].Split(',').Count) outstanding measurements. Keep the guest awake."
        try{
            & (Join-Path $base 'Submit.ps1') -Study $script:run -Batch $batch -Cases $remaining[0] -Watch
        } catch {
            Write-Host "Review the first failure. To collect only unverified flights after diagnosis, run Run-Complete-Steps.cmd 04 -Study $script:run"
            throw
        }
    }
    Invoke-LocalTool 'accept.py' @()
    Invoke-LocalTool 'audit.py' @('--build')
    Invoke-LocalTool 'publish.py' @()
    Invoke-LocalTool 'orbit.py' @()
    Test-Study
}
function Invoke-TransferTest {
    $dir=Get-StudyFolder
    Test-Study
    if($UseExistingResults -or $script:run -eq $published -or (Test-Path -LiteralPath (Join-Path $dir 'Transfer/study.json'))){
        if(!(Test-Path -LiteralPath (Join-Path $dir 'Transfer/study.json'))){throw 'This study has no supplementary record.'}
        return
    }
    $parent=Join-Path $dir 'Transfer'
    New-Item -ItemType Directory -Path $parent -Force|Out-Null
    $remaining=@(Invoke-LocalTool 'accept.py' @('--missing','--transfer')|Where-Object {$_})
    if($remaining.Count){
        $batch="approach-$(Get-RunToken)"
        & (Join-Path $base 'Submit.ps1') -Study $script:run -Batch $batch -Cases $remaining[0] -Watch -Approach
    }
    Invoke-LocalTool 'accept.py' @('--transfer')
    Invoke-LocalTool 'audit.py' @('--build','--transfer')
    Invoke-LocalTool 'publish.py' @('--transfer')
    Invoke-LocalTool 'orbit.py' @()
    $script:checked.Clear()
    Test-Study
}
function Invoke-TrainingStudy {
    if($script:run -eq $published){Test-Study;return}
    $dir=Get-StudyFolder
    $target=Join-Path $dir 'Ablation/summary.json'
    if($UseExistingResults -or $script:run -eq $published -or (Test-Path -LiteralPath $target)){
        if(!(Test-Path -LiteralPath $target)){throw 'No saved training comparison exists for this study.'}
        & (Join-Path $base 'Ablation\Run.ps1') -Study $script:run -VerifyOnly
    }else{
        & (Join-Path $base 'Ablation\Run.ps1') -Study $script:run
    }
}
function Invoke-ReplicationStudy {
    if($script:run -eq $published){Test-Study;return}
    $dir=Get-StudyFolder
    $target=Join-Path $dir 'Replication/summary.json'
    if($UseExistingResults -or $script:run -eq $published -or (Test-Path -LiteralPath $target)){
        if(!(Test-Path -LiteralPath $target)){throw 'No saved new layout comparison exists for this study.'}
        & (Join-Path $base 'Replication\Run.ps1') -Study $script:run -VerifyOnly
    }else{
        & (Join-Path $base 'Replication\Run.ps1') -Study $script:run
    }
}
function Invoke-DetourTest {
    $dir=Get-StudyFolder
    Test-Study
    if(!(Test-Path -LiteralPath (Join-Path $dir 'Transfer/study.json'))){throw 'Run stage 13 before the virtual-goal experiment.'}
    $target=Join-Path $dir 'Guidance/study.json'
    if($UseExistingResults -or $script:run -eq $published -or (Test-Path -LiteralPath $target)){
        if(!(Test-Path -LiteralPath $target)){throw 'No saved virtual-goal comparison exists for this study.'}
        return
    }
    $remaining=@(Invoke-LocalTool '..\Guidance\review.py' @('--missing')|Where-Object {$_})
    if($remaining.Count){
        $batch="detour-$(Get-RunToken)"
        & (Join-Path $base 'Submit.ps1') -Study $script:run -Batch $batch -Cases $remaining[0] -Watch -VirtualGoal
    }
    Invoke-LocalTool '..\Guidance\review.py' @('--build')
    Invoke-LocalTool 'orbit.py' @()
    $script:checked.Clear()
    Test-Study
}
function Open-EvidenceIndex {
    Test-Study
    $dest=Get-StudyFolder
    $tool=Join-Path $base 'Tools\catalog.py'
    $trace=Join-Path $base "Logs\catalog-$(Get-RunToken).log"
    if(!$py){$py=Get-FlightPython}
    $proc=Start-Process -FilePath $py -WindowStyle Hidden -ArgumentList ('-B -I "{0}" "{1}"' -f $tool,$dest) -PassThru -RedirectStandardError $trace -RedirectStandardOutput ($trace+'.out')
    if($proc.WaitForExit(1400) -and $proc.ExitCode){throw "Review tool stopped. See $trace"}
}
function Open-AllLab {
    Initialize-Replay
    Invoke-LocalTool 'verify_lab.py' @()
    Invoke-LocalTool 'all_lab.py' @('--check')
    Open-StudyItem (Join-Path (Get-StudyFolder) 'Isaac-All.html')
}
function Open-LabViewer {
    & (Join-Path $base 'Run-Isaac.ps1') -Study $script:run
}
function Open-Pairs {
    Test-Study
    $page=if($Approach){'Transfer/Compare.html'}else{'Compare.html'}
    Open-StudyItem (Join-Path (Get-StudyFolder) $page)
}
function Open-GazeboViewer([string]$Mode='demo'){
    Test-Study
    & (Join-Path $base 'Deploy.ps1') -Study $script:run -Mode $Mode
}
function Open-FlightExhibition([switch]$LocalOnly) {
    Test-Study
    Open-Pairs
    Open-StudyItem (Join-Path (Get-StudyFolder) 'Flight-3D.html')
    if($Offline){Write-Host 'Offline replay only.';return}
    if(Get-FlightPython -Isaac -Optional){Open-LabViewer}
    else{Write-Warning 'Live Isaac Lab unavailable. Set UAV_ISAAC_VENV or run isaac_lab\setup.ps1 install.'}
    if(!$LocalOnly){
        . (Join-Path $root 'setup\flight-guest\Guest.ps1')
        $guestHome=Get-FlightGuestHome
        if((Test-Path -LiteralPath (Join-Path $guestHome 'guest-identity')) -and
           (Test-Path -LiteralPath (Join-Path $guestHome 'known_hosts'))){Open-GazeboViewer}
        else{Write-Warning 'Guest not configured. Configure the local simulator using setup/flight-guest and UAV_GUEST_HOME.'}
    }
}
function Invoke-LiveFlight {
    Initialize-Replay
    $parts=$Case.Split('+')
    if($parts[0] -cnotin $script:cases -or ($parts[1] -eq 'PPO-v1' -and !$parts[0].StartsWith('u_trap'))){throw 'Unsupported case.'}
    $dir=Get-StudyFolder
    $original=$script:run
    $script:run="live-$(Get-RunToken)"
    $dest=Get-StudyFolder
    New-Item -ItemType Directory -Path $dest|Out-Null
    foreach($file in 'actor_v2.json','winner.json'){
        Copy-Item -LiteralPath (Join-Path $dir $file) -Destination $dest
    }
    try{
        $vg=$parts[1] -eq 'APF-VG'
        & (Join-Path $base 'Submit.ps1') -Study $script:run -Batch single -Cases $Case -Watch -VirtualGoal:$vg -Approach:($Approach -and !$vg)
        $record=if($vg){"Guidance/single/$Case"}elseif($Approach){"Transfer/single/$Case"}else{"single/$Case"}
        Invoke-LocalTool 'orbit.py' @('--single',$record)
        Open-StudyItem (Join-Path $dest 'Flight-3D.html')
    } finally {$script:run=$original}
}

$actions=[ordered]@{
    '01'='Verify recorded views or the raw data of a named local study'
    '02'='Start a new study and train PPO with three seeds'
    '03'='Evaluate APF, prior PPO and selected PPO in Isaac Lab'
    '04'='Acquire outstanding ROS 2 and PX4 SITL flights, then verify and publish'
    '05'='Open the live six-scene Isaac Lab loop'
    '06'='Open all recorded PX4 flight pairs in Gazebo'
    '07'='Open the interactive comparison of both simulators'
    '08'='Build and check the offline simulation viewers without opening any windows'
    '09'='Install the English Ubuntu desktop actions'
    '10'='Start or reuse the Ubuntu desktop at 1920 x 1080'
    '11'='Run one fresh ROS 2 and PX4 SITL flight with live telemetry'
    '12'='Verify the active study and print its folder'
    '13'='Collect or check the optional approach-speed comparison for the active study'
    '14'='Open the local SQLite flight record and notes window'
    '15'='Compare all 106 Isaac Lab layouts and five sensitivity checkpoints'
    '16'='Train or review the controlled Isaac Lab study across 24 checkpoints'
    '17'='Collect or review six APF virtual-goal flights against the filter controls'
    '18'='Open the interactive 3D viewer for every recorded PX4 flight'
    '19'='Evaluate four controllers on 180 new Isaac Lab layouts or review the saved flights'
}
function Invoke-FlightStage([string]$Id){
    if($Id -match '^[1-9]$'){$Id="0$Id"}
    if(!$actions.Contains($Id) -or ($Workflow -eq 'WindowsSteps' -and $Id -notin '01','02','03','05','07','08','12','14','15','16','18','19')){throw "Invalid stage $Id"}
    Write-Host "$Id $($actions[$Id])"
    if($UseExistingResults){$script:run=if($Study){$Study}else{$published};if($Id -eq '11'){throw 'Stage 11 always captures a new flight. Remove -UseExistingResults.'}}
    switch($Id){
        '01' {Confirm-Study}
        '02' {if($UseExistingResults){Test-Study}else{New-Study; Invoke-Training}}
        '03' {if($UseExistingResults){Test-Study}else{Resume-Study;Invoke-LabEvaluation}}
        '04' {
            if(!$UseExistingResults){
                Resume-Study
                $target=Get-StudyFolder
                if($script:run -eq $published -or !(Test-Path -LiteralPath $target) -or
                    !(Get-ChildItem -LiteralPath $target -Force | Select-Object -First 1)){
                    New-Study -ReuseActor
                }
                Invoke-GazeboTest
            }else{Test-Study}
        }
        '05' {if(!$UseExistingResults){Resume-Study};Open-LabViewer}
        '06' {if(!$UseExistingResults){Resume-Study};Open-GazeboViewer}
        '07' {if(!$UseExistingResults){Resume-Study};Open-Pairs}
        '08' {Restore-StudyViews}
        '09' {if(!$UseExistingResults){Resume-Study};Open-GazeboViewer 'install'}
        '10' {& (Join-Path $root 'Run-Ubuntu-GUI.cmd') -NonInteractive;if($LASTEXITCODE){throw 'Guest unavailable.'}}
        '11' {Invoke-LiveFlight}
        '12' {if(!$UseExistingResults){Resume-Study};Test-Study;Write-Host (Get-StudyFolder)}
        '13' {if(!$UseExistingResults){Resume-Study};Invoke-TransferTest}
        '14' {if(!$UseExistingResults){Resume-Study};Open-EvidenceIndex}
        '15' {if(!$UseExistingResults){Resume-Study};Open-AllLab}
        '16' {if(!$UseExistingResults){Resume-Study};Invoke-TrainingStudy;Open-StudyItem (Join-Path (Get-StudyFolder) 'Ablation/Compare.html')}
        '17' {if(!$UseExistingResults){Resume-Study};Invoke-DetourTest;Open-StudyItem (Join-Path (Get-StudyFolder) 'Guidance/Compare.html')}
        '18' {if(!$UseExistingResults){Resume-Study};Test-Study;Open-StudyItem (Join-Path (Get-StudyFolder) 'Flight-3D.html')}
        '19' {if(!$UseExistingResults){Resume-Study};Invoke-ReplicationStudy;Open-StudyItem (Join-Path (Get-StudyFolder) 'Replication/Compare.html')}
    }
}
Push-Location -LiteralPath $root
try {
    if($Resume -and ($Workflow -notin 'Full','Test' -or $UseExistingResults -or !$Study -or $Study -eq $published)){
        throw 'Use -Resume with a named fresh study and the original test or complete launcher.'
    }
    if($Offline -and $Workflow -notin 'Demo','WindowsDemo'){throw 'Use -Offline with a demonstration launcher only.'}
    switch($Workflow) {
        'Demo' {Open-FlightExhibition}
        'WindowsDemo' {Open-FlightExhibition -LocalOnly}
        'Check' {Confirm-Study}
        'Install' {Open-GazeboViewer 'install'}
        'Gazebo' {Open-GazeboViewer}
        'Live' {if($UseExistingResults){throw 'Fresh flights cannot use -UseExistingResults.'};Invoke-LiveFlight}
        'Isaac' {Open-LabViewer}
        'View' {Open-Pairs}
        'AllLab' {Open-AllLab}
        'Orbit' {Test-Study;Open-StudyItem (Join-Path (Get-StudyFolder) 'Flight-3D.html')}
        'Holdout' {Invoke-ReplicationStudy;Open-StudyItem (Join-Path (Get-StudyFolder) 'Replication/Compare.html')}
        'TrainingStudy' {Invoke-TrainingStudy;Open-StudyItem (Join-Path (Get-StudyFolder) 'Ablation/Compare.html')}
        'VirtualGoal' {Invoke-DetourTest;Open-StudyItem (Join-Path (Get-StudyFolder) 'Guidance/Compare.html')}
        'Log' {Open-EvidenceIndex}
        'Transfer' {Invoke-TransferTest;Open-StudyItem (Join-Path (Get-StudyFolder) 'Transfer/Compare.html')}
        {$_ -in 'Full','Test'} {
            if(!$UseExistingResults){
                if($Study){Assert-StudySource ($Train -or $Workflow -eq 'Full')}
                if($Resume -and (Test-Path -LiteralPath (Join-Path (Get-StudyFolder) 'study.json'))){
                    Set-ActiveStudy
                    Restore-StudyViews
                }
                elseif($Train -or $Workflow -eq 'Full'){
                    New-Study
                    Invoke-Training
                    Invoke-LabEvaluation
                    if(!$MainOnly){Invoke-TrainingStudy;Invoke-ReplicationStudy}
                }
                else{New-Study -ReuseActor}
                Invoke-GazeboTest
                if(!$MainOnly){Invoke-TransferTest;Invoke-DetourTest}
            }else{Test-Study}
            if($Workflow -eq 'Full' -or $Show){Open-FlightExhibition}
        }
        {$_ -in 'Steps','WindowsSteps'} {
            if($Stage){Invoke-FlightStage $Stage}
            else {
                do {
                    Write-Host "WIA3002 | Stages. For a presentation use Run-Complete-Demo.cmd."
                    foreach($key in $actions.Keys){
                        if($Workflow -ne 'WindowsSteps' -or $key -in '01','02','03','05','07','08','12','14','15','16','18','19'){Write-Host "$key  $($actions[$key])"}
                    }
                    if($NonInteractive){break}
                    $next=Read-Host 'Select one stage or Q to leave the menu'
                    if(!$next -or $next -eq 'Q'){break}
                    Invoke-FlightStage $next
                }while($true)
            }
        }
    }
    Write-Host 'Finished. Open viewers remain available.'
}finally{Pop-Location}
