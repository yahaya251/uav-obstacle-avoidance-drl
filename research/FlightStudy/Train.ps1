[CmdletBinding()]
param([Parameter(Mandatory)][ValidatePattern('^[a-zA-Z0-9_-]+$')][string]$Study,
      [ValidateSet(7,17,27)][int[]]$Seeds=@(7,17,27))
$homeDir=$PSScriptRoot
. (Join-Path $homeDir '..\Final\Isaac\Runtime.ps1')
$dir=Join-Path $homeDir "Runs\$Study"
New-Item -Type Directory -Force -Path $dir|Out-Null
foreach($s in $Seeds) {
    $out=Join-Path $dir "seed$s"
    if(Test-Path -LiteralPath (Join-Path $out 'training.json')){
        Write-Host "Training receipt already present for $s. Reusing it.";continue
    }
    if(Test-Path -LiteralPath $out){throw "Partial training directory. Use a new study name: $out"}
    & $python -B -u (Join-Path $root 'isaac_lab\windows_process.py') (Join-Path $homeDir 'Policy\train.py') --output $out --seed $s 2>&1 | Tee-Object -FilePath "$out.log"
    if($LASTEXITCODE -or !(Test-Path -LiteralPath "$out\training.json")){throw "Training did not finish for $s"}
}
