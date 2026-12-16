[CmdletBinding()]
param([ValidatePattern('^[a-zA-Z0-9_-]+$')][string]$Study='study01',[switch]$TrainOnly,[switch]$VerifyOnly)
$ErrorActionPreference='Stop'
Set-StrictMode -Version Latest
$src=$PSScriptRoot
$parent=(Get-Item $src).Parent.FullName
$dir=Join-Path $parent "Runs\$Study"
$target=Join-Path $dir 'Ablation'
if(!(Test-Path -LiteralPath "$dir\sensitivity\manifest.json")){throw 'Run the main Isaac Lab study and sensitivity checks first.'}
 . (Join-Path $parent 'Host.ps1')
$quick=Get-FlightPython
if(!$VerifyOnly){
    . (Join-Path $parent '..\Final\Isaac\Runtime.ps1')
    New-Item -ItemType Directory -Path $target -Force|Out-Null
    foreach($setting in 'long1','long2','short1'){
        foreach($runSeed in 7,17,27){
            $out=Join-Path $target "$setting\seed$runSeed"
            if(Test-Path -LiteralPath (Join-Path $out 'training.json')){Write-Host "Preserving $setting seed $runSeed";continue}
            if(Test-Path -LiteralPath $out){throw "Partial training at $out. Inspect the log before retrying."}
            Write-Host "Post-selection comparison $setting $runSeed $(Get-Date -Format HH:mm:ss)"
            & $python -B -u (Join-Path $root 'isaac_lab\windows_process.py') (Join-Path $src 'fit.py') --output $out --cell $setting --seed $runSeed 2>&1|Tee-Object (Join-Path $target "$setting-$runSeed.log")
            if($LASTEXITCODE -or !(Test-Path -LiteralPath "$out\training.json")){throw "Incomplete training at $out"}
        }
    }
    if($TrainOnly){Write-Host 'Training complete. The deployment is unchanged.';return}
    if(!(Test-Path -LiteralPath "$target\manifest.json")){
        & $python -B -u (Join-Path $root 'isaac_lab\windows_process.py') (Join-Path $src 'evaluate.py') $dir 2>&1 |Tee-Object (Join-Path $target 'evaluate.log')
        if($LASTEXITCODE){throw 'Secondary evaluation stopped.'}
    }
}
& $quick -B -I (Join-Path $src 'summarize.py') $dir $(if($VerifyOnly){'--check'}else{'--build'})
if($LASTEXITCODE){throw 'Ablation verification failed.'}
