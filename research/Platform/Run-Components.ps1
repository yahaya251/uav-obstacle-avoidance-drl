#Requires -Version 7.0
[CmdletBinding()]
param(
    [Parameter(Mandatory)][ValidatePattern('^[a-zA-Z0-9][a-zA-Z0-9_-]{0,45}$')][string]$Run,
    [switch]$Plan, [switch]$NonInteractive
)
$ErrorActionPreference='Stop'
Set-StrictMode -Version Latest
if($Run -match '^(con|prn|aux|nul|com[1-9]|lpt[1-9])$'){throw 'Reserved run name.'}
$base=[IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..\..'))
$study=Join-Path $base "research\FlightStudy\Runs\$Run"
$output=Join-Path $study 'components'
$trained=Join-Path $output 'models'
$report=Join-Path $output 'panel'
if($Plan){
    Write-Host "Requires a complete training study for $Run. A campaign with published weights lacks the three training checkpoints."
    Write-Host "Rebuild supervised starting policies for seeds 7, 17 and 27. Run two additional Kit training jobs per seed."
    Write-Host "Compare five policies on 200 layouts under seven conditions. Never reselect the actor."
    Write-Host "Output: $output"
    return
}
if(Test-Path -LiteralPath $output){throw "Preserve the existing results under $output. Use a new training study."}
foreach($item in 'winner.json','actor_v2.json','seed7\training.json','seed17\training.json','seed27\training.json'){
    if(!(Test-Path -LiteralPath (Join-Path $study $item) -PathType Leaf)){
        throw "Missing $item. Run Train with an unused ID before this analysis."
    }
}
. (Join-Path $base 'research\Final\Isaac\Runtime.ps1')
$kit=Get-FlightPython -Isaac
$worker=Join-Path $base 'isaac_lab\windows_process.py'
$entry=Join-Path $PSScriptRoot 'train_components.py'
$analysis=Join-Path $PSScriptRoot 'components.py'
New-Item -ItemType Directory -Path $output | Out-Null
foreach($seed in 7,17,27){
    & $kit -B -u $worker $entry --study $study --output $trained --seed $seed 2>&1 |
        Tee-Object -FilePath (Join-Path $output "components-$seed.log")
    if($LASTEXITCODE){throw "Component training failed for seed $seed. Keep the log and partial files."}
}
& $kit -B -I -u $analysis --study $study --trained $trained --output $report
if($LASTEXITCODE){throw 'Component diagnostic failed.'}
$summarize=Join-Path $PSScriptRoot 'contrasts.py'
& $kit -B -I $summarize --study $study --panel $report
if($LASTEXITCODE){throw 'Paired comparison failed.'}
& $kit -B -I $summarize --study $study --panel $report --check
if($LASTEXITCODE){throw 'Component verification failed.'}
