[CmdletBinding()]
param([ValidatePattern('^[a-zA-Z0-9_-]+$')][string]$Study='study01',[switch]$VerifyOnly,[switch]$EvaluateOnly)
$src=$PSScriptRoot
$parent=(Get-Item -LiteralPath $src).Parent.FullName
$ErrorActionPreference='Stop'
Set-StrictMode -Version Latest
$dir=Join-Path $parent "Runs\$Study"
$dest=Join-Path $dir 'Replication'
 . (Join-Path $parent 'Host.ps1')
$quick=Get-FlightPython
if(!$VerifyOnly -and !(Test-Path -LiteralPath (Join-Path $dest 'manifest.json'))){
    . (Join-Path $parent '..\Final\Isaac\Runtime.ps1')
    & $quick -I -B (Join-Path $src 'sample.py') $dir --freeze
    if($LASTEXITCODE){throw 'Sample lock failed'}
    & $python -B -u (Join-Path $root 'isaac_lab\windows_process.py') (Join-Path $src 'sample.py') $dir --evaluate 2>&1 | Tee-Object (Join-Path $dest 'run.log')
    if($LASTEXITCODE -or !(Test-Path -LiteralPath (Join-Path $dest 'manifest.json'))){throw 'Review the holdout log.'}
}
if(!$EvaluateOnly){
    & $quick -I -B (Join-Path $src 'verify.py') $dir $(if($VerifyOnly){'--check'}else{'--build'})
    if($LASTEXITCODE){throw 'Holdout verification failed'}
}
