[CmdletBinding()]
param([Parameter(Mandatory)][ValidatePattern('^[a-zA-Z0-9_-]+$')][string]$Study)
$homeDir=$PSScriptRoot
$dir=Join-Path $homeDir "Runs\$Study"
if(!(Test-Path -LiteralPath (Join-Path $dir 'sensitivity\manifest.json'))){
    . (Join-Path $homeDir '..\Final\Isaac\Runtime.ps1')
    if(Test-Path -LiteralPath (Join-Path $dir 'sensitivity')){throw 'Partial sensitivity study. Inspect it before proceeding.'}
    & $python -B -u (Join-Path $root 'isaac_lab\windows_process.py') (Join-Path $homeDir 'Policy\sensitivity.py') $dir 2>&1|Tee-Object (Join-Path $dir 'sensitivity.log')
    if($LASTEXITCODE -or !(Test-Path -LiteralPath (Join-Path $dir 'sensitivity\manifest.json'))){throw 'Incomplete secondary analysis.'}
}
Write-Host 'Supplementary checkpoints are available. Selection remains frozen.'
