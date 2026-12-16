[CmdletBinding()]
param([Parameter(Mandatory)][ValidatePattern('^[a-zA-Z0-9_-]+$')][string]$Study,
 [Parameter(Mandatory)][ValidatePattern('^[a-zA-Z0-9_-]+$')][string]$Batch)
$ErrorActionPreference='Stop'
$path=Join-Path $PSScriptRoot "..\Runs\$Study\$Batch"
$dest=(Get-Content -LiteralPath (Join-Path $path guest-id.txt) -Raw).Trim()
if($dest -cnotmatch '^uav-nav-runtime/fst/[0-9a-f-]+$'){throw "Unexpected session id"}
$config=Join-Path $path guest.conf
foreach($p in Get-ChildItem -Path (Join-Path $path '*\capture\power.json') -File){
    $id=$p.Directory.Parent.Name
    $record=Get-Content -LiteralPath $p.FullName -Raw|ConvertFrom-Json
    $log=$record.ulog
    if($log -cnotmatch '^[0-9_-]+\.ulg$' -or $id -cnotmatch '^[a-z0-9_-]+\+(PPO(-v1)?|APF)$'){throw 'Unexpected flight identifiers'}
    $out=Join-Path $p.Directory.FullName $log
    if(!(Test-Path -LiteralPath $out)){
        & scp.exe -F $config "wia3002-ubuntu:$dest/records/$id/px4-work/log/*/$log" $out
        if($LASTEXITCODE){throw "Missing $log"}
    }
    if((Get-FileHash -LiteralPath $out).Hash -ne $record.sha256){throw "Hash mismatch in $log"}
    Write-Host "$id verified $log"
}
