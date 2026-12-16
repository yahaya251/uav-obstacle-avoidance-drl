# Live paired demonstration by default. Use -Headless to check six resets without a GUI.
[CmdletBinding()]
param([switch]$Headless,[ValidatePattern("^[a-zA-Z0-9_-]+$")][string]$Study="study01")
. (Join-Path $PSScriptRoot '..\Final\Isaac\Runtime.ps1')
$adapter=Join-Path $PSScriptRoot 'Policy\demo.py'
$studyDir=Join-Path $PSScriptRoot "Runs\$Study"
if($Study -eq "study01"){$studyDir=Join-Path $PSScriptRoot "Fixtures"}
$kind=if ($Headless) { 'smoke' } else { 'gui' }
$run=Join-Path $PSScriptRoot "Displays\$kind-$stamp"
$output=Join-Path $run 'demo'
$manifest=Join-Path $output 'manifest.json'
if (-not $Headless) {
    $running=Get-CimInstance Win32_Process -Filter "Name='python.exe'" | Where-Object {
        $_.CommandLine -and $_.CommandLine.Contains($adapter,[StringComparison]::OrdinalIgnoreCase) -and
        ($_.CommandLine.Contains('"'+$studyDir+'"',[StringComparison]::OrdinalIgnoreCase) -or $_.CommandLine.EndsWith(" "+$studyDir,[StringComparison]::OrdinalIgnoreCase)) -and
        $_.CommandLine -notmatch '--headless|--audit'
    }
    if ($running) {
        Write-Host 'The six-case Isaac Lab demonstration is already starting or open.'
        return
    }
}
New-Item -Path $run -ItemType Directory -Force | Out-Null
Write-Host "Isaac Lab six-layout exhibition. Left APF, right selected PPO. Output: $run"
if ($Headless) {
    Push-Location -LiteralPath $root
    try {
        & $python -B -u (Join-Path $root 'isaac_lab\windows_process.py') $adapter --study $studyDir --output $output --headless --cycles 6 2>&1 |
            Tee-Object -FilePath (Join-Path $run 'smoke.log')
        if ($LASTEXITCODE -ne 0) { throw "Isaac Lab smoke check failed. See $run\smoke.log" }
        & (Get-FlightPython) -B -I -S $adapter --study $studyDir --audit $output |
            Tee-Object -FilePath (Join-Path $run 'audit.json')
        if ($LASTEXITCODE -ne 0) { throw 'The paired demo audit failed.' }
    } finally { Pop-Location }
    return
}
$options=@{
    FilePath=$python
    ArgumentList=('-B -u "{0}" --output "{1}" --study "{2}"' -f $adapter,$output,$studyDir)
    WorkingDirectory=$root
    WindowStyle='Hidden'
    RedirectStandardOutput=(Join-Path $run 'gui.log')
    RedirectStandardError=(Join-Path $run 'gui-errors.log')
    PassThru=$true
}
# Hide the helper console only. The original Kit viewport stays open independently.
$process=Start-Process @options
# Cold RTX shader compilation on a new installation can take several minutes.
for ($wait=0; $wait -lt 600; $wait++) {
    if ($wait -and $wait % 30 -eq 0) { Write-Host "Waiting for the first Kit frame ($wait s). See $run\gui.log" }
    if ($process.WaitForExit(1000)) { throw "Isaac Lab exited during startup. Inspect $run" }
    if (Test-Path -LiteralPath $manifest -PathType Leaf) {
        $state=Get-Content -LiteralPath $manifest -Raw | ConvertFrom-Json
        if ($state.status -eq 'running' -and -not $state.headless) {
            Write-Host "Kit has entered the live loop. Close the Isaac Lab window to stop. Output: $output"
            return
        }
    }
}
throw "Isaac Lab has not entered the live loop. The process was left running. Inspect $run"
