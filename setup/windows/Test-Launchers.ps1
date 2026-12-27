#Requires -Version 7.0
# Non-GUI regression suite. Invoke the user-facing batch files from outside the checkout.
[CmdletBinding()]
param()
$ErrorActionPreference = 'Stop'
$root = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..\..'))
function Invoke-Launcher([string]$Name, [string[]]$Options, [string]$Expected, [int]$Count = 1) {
    $command = Join-Path $root "$Name.cmd"
    $lines = @(& $command @Options -NonInteractive 2>&1 | ForEach-Object { $_.ToString() })
    if ($LASTEXITCODE -or @($lines -match $Expected).Count -ne $Count) {
        throw "Failed $Name $Options ($LASTEXITCODE). Output follows.$([Environment]::NewLine)$($lines -join [Environment]::NewLine)"
    }
    Write-Host "PASS $Name $Options"
}
Push-Location -LiteralPath (Split-Path -Parent $root)
try {
    Invoke-Launcher 'Run-Qingyun' @() 'Review: .*Review\.html'
    Invoke-Launcher 'Run-Qingyun-Steps' @() '^\d{2}  ' 12
    Invoke-Launcher 'Run-Qingyun' @('-Mode','Stress','-Run','plan_only','-Plan') 'Selected mode Stress'
    Invoke-Launcher 'Run-Qingyun' @('-Mode','Regression','-Run','plan_only','-Plan') 'Selected mode Regression'
    Invoke-Launcher 'Run-Qingyun' @('-Mode','LossReview','-Offline') 'Review: .*Loss\.html'
    Invoke-Launcher 'Run-Loss-Review' @('-Offline') 'Review: .*Loss\.html'
    Invoke-Launcher 'Run-Transfer-Review' @('-Offline') 'Review: .*Transfer\.html'
    Invoke-Launcher 'Run-Qingyun' @('-Mode','Transfer','-Offline') 'Review: .*Transfer\.html'
    Invoke-Launcher 'Run-Qingyun-Full' @('-WithRegression','-Plan') 'Selected mode Full'
    Invoke-Launcher 'Run-Qingyun-Full' @('-Plan') 'Selected mode Full'
    Invoke-Launcher 'Run-Qingyun-Isaac' @('-Plan') 'Selected mode Demo'
    Invoke-Launcher 'Run-Qingyun-Ubuntu' @('-Plan') 'Selected mode Desktop'
    Invoke-Launcher 'Run-Qingyun' @('-Mode','Check') 'Verified Qingyun-2 review'
    Invoke-Launcher 'Run-Qingyun' @('-Mode','Records','-Offline') 'SQLite review verified 363 measurements'
    Invoke-Launcher 'Run-Complete-Demo' @('-Offline') 'Review: .*Platform.*(Review|Loss|Transfer)\.html' 3
    Invoke-Launcher 'Run-Complete' @('-Run','plan_only','-Plan') 'Selected mode Full'
    Invoke-Launcher 'Run-Complete-Steps' @() '^\d{2}  ' 12
    Invoke-Launcher 'Run-Complete-Steps' @('-Study','study01') '^\d{2}  ' 19
    Invoke-Launcher 'Run-Windows-Steps' @() '^\d{2}  ' 7
    Invoke-Launcher 'Run-Windows-Steps' @('-Study','study01') '^\d{2}  ' 12
    Invoke-Launcher 'Check-Project' @() 'Verified Qingyun-2 review'
    Invoke-Launcher 'Check-Project' @('-Study','study01') 'Offline validation complete for study01'
    Invoke-Launcher 'Run-Final-Test' @('-Plan') 'Selected mode Full'
    Invoke-Launcher 'Run-Flight-Review' @() 'Review: .*Platform.*Review\.html'
    Invoke-Launcher 'Run-Flight-3D' @() 'Review: .*Platform.*Review\.html'
    Invoke-Launcher 'Run-Flight-Log' @('-Offline') 'SQLite review verified 363 measurements'
    Invoke-Launcher 'Run-Isaac-Review' @() '#track=isaac&layout=single_obstacle-50001&method=PPO'
    Invoke-Launcher 'Install-Ubuntu-Steps' @('-Plan') 'Selected mode Install'
    Invoke-Launcher 'Run-Gazebo-Flight' @('-Plan') 'Selected mode Desktop'
    Invoke-Launcher 'Run-PPO-Compare' @('-Plan') 'Selected mode Demo'
    Invoke-Launcher 'Run-Windows-Demo' @('-Offline') 'Review: .*Platform.*Review\.html'
    Invoke-Launcher 'Run-Live-Flight' @('-Plan','-Case','staggered-50012+PPO') 'Selected mode Live'
    Invoke-Launcher 'Run-Complete-Demo' @('-Plan') 'Selected mode Exhibit'
    Invoke-Launcher 'Run-Final-Test' @('-UseExistingResults') 'Offline validation complete for study01'
    Invoke-Launcher 'Run-Complete-Steps' @('04','-UseExistingResults') 'Offline validation complete for study01'
    Invoke-Launcher 'Run-Windows-Steps' @('03','-UseExistingResults') 'Offline validation complete for study01'
    Invoke-Launcher 'Run-Windows-Steps' @('08') 'Offline validation complete for study01'
    foreach($invalid in @(
        @('-Mode','Live','-Case','not_registered+PPO','-Plan'),
        @('-Mode','Gazebo','-Offline'),
        @('-Mode','Gazebo','-Run','plan_only','-BaselineRun','plan_only','-Plan'),
        @('-Mode','Isaac','-Run','plan_only','-BaselineRun','other','-Plan'),
        @('-Mode','Replay','-Run','missing_example_review'),
        @('-Mode','Desktop','-Run','missing_example_review'),
        @('-Mode','Full','-Run','../untrusted','-Plan')
    )){
        # PowerShell 7.3+ can turn the requested process rejection into a
        # terminating error. Inspect the status for these seven negative tests.
        $savedNativePreference = $PSNativeCommandUseErrorActionPreference
        try {
            $PSNativeCommandUseErrorActionPreference = $false
            $messages = @(& (Join-Path $root 'Run-Qingyun.cmd') @invalid -NonInteractive 2>&1)
            $status = $LASTEXITCODE
        } finally {
            $PSNativeCommandUseErrorActionPreference = $savedNativePreference
        }
        if ($status -ne 1 -or !$messages) {throw "Expected rejection: $invalid. Exit $status."}
        Write-Host "PASS rejected $invalid"
    }
    # End on a successful native call so a dot-sourced caller also sees success.
    Invoke-Launcher 'Run-Complete-Steps' @('12','-UseExistingResults') 'Offline validation complete for study01'
    Write-Host 'Recorded data verified. No training or new flight was requested.'
} finally { Pop-Location }
