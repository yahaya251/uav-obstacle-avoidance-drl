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
    Invoke-Launcher 'Run-Complete-Steps' @() '^\d{2}  ' 19
    Invoke-Launcher 'Run-Windows-Steps' @() '^\d{2}  ' 12
    Invoke-Launcher 'Check-Project' @() 'Offline validation complete for study01'
    Invoke-Launcher 'Run-Final-Test' @('-UseExistingResults') 'Offline validation complete for study01'
    Invoke-Launcher 'Run-Complete-Steps' @('04','-UseExistingResults') 'Offline validation complete for study01'
    Invoke-Launcher 'Run-Windows-Steps' @('03','-UseExistingResults') 'Offline validation complete for study01'
    Invoke-Launcher 'Run-Windows-Steps' @('08') 'Offline validation complete for study01'
    Invoke-Launcher 'Run-Complete-Steps' @('12','-UseExistingResults') 'Offline validation complete for study01'
    Write-Host 'Recorded data verified. No training or new flight was requested.'
} finally { Pop-Location }
