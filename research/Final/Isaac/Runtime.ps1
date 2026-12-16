# Shared setup for local simulation only. Pretrained inference uses a checked JSON export.
$ErrorActionPreference='Stop'
Set-StrictMode -Version Latest
$root=(Get-Item -LiteralPath $PSScriptRoot).Parent.Parent.Parent.FullName
$repo=$root
$lab=Join-Path $repo 'isaac_lab'
. (Join-Path $root 'research\FlightStudy\Host.ps1')
$python=Get-FlightPython -Isaac
if ($env:OMNI_KIT_ACCEPT_EULA -cne 'yes') {
    Write-Host 'https://docs.isaacsim.omniverse.nvidia.com/6.2.0/common/NVIDIA_Omniverse_License_Agreement.html'
    if (Get-Variable -Name NonInteractive -ValueOnly -ErrorAction SilentlyContinue) {
        throw 'Non-interactive Kit launch requires prior license acceptance. Run interactively to review the license.'
    }
    if ((Read-Host 'If you accept the NVIDIA license for this process, type YES') -cne 'YES') {
        throw 'License acceptance is required to launch Isaac Lab.'
    }
    $env:OMNI_KIT_ACCEPT_EULA='yes'
}
$env:PYTHONUTF8='1'
$env:PYTHONDONTWRITEBYTECODE='1'
$env:OMP_NUM_THREADS='1'
$env:MKL_NUM_THREADS='1'
if(!$env:UAV_ISAAC_PORTABLE_ROOT){$env:UAV_ISAAC_PORTABLE_ROOT=Join-Path $root '.windows\kit'}
if(!$env:WARP_CACHE_PATH){$env:WARP_CACHE_PATH=Join-Path $root '.windows\warp'}
$env:PYTHONPATH=Join-Path $repo 'src'
$stamp='{0}-{1}' -f (Get-Date -Format 'yyyyMMdd-HHmmss'),([guid]::NewGuid().ToString('N').Substring(0,8))
