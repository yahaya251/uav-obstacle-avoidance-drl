# Resolve runtime tools without changing the machine or the caller's Git configuration.
function Get-FlightPython {
    param([switch]$Isaac, [switch]$Optional)
    $checkout = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..\..'))
    if ($Isaac) {
        $venv = if ($env:UAV_ISAAC_VENV) {$env:UAV_ISAAC_VENV} else {Join-Path $checkout '.windows\isaac'}
        $candidates = @((Join-Path $venv 'Scripts\python.exe'))
    } else {
        $candidates = if ($env:UAV_PLANAR_VENV) {
            @((Join-Path $env:UAV_PLANAR_VENV 'Scripts\python.exe'))
        } else {
            @((Join-Path $checkout '.venv-planar\Scripts\python.exe'), (Join-Path $checkout '.windows\planar\Scripts\python.exe'))
        }
    }
    foreach ($candidate in $candidates) {
        if (Test-Path -LiteralPath $candidate -PathType Leaf) { return (Get-Item -LiteralPath $candidate).FullName }
    }
    if (!$Isaac -and !$env:UAV_PLANAR_VENV) {
        $cmd = Get-Command python.exe -CommandType Application -ErrorAction SilentlyContinue | Select-Object -First 1
        if ($cmd -and $cmd.Source -notmatch '\\Microsoft\\WindowsApps\\') { return $cmd.Source }
    }
    if ($Optional) { return }
    if ($Isaac) { throw 'Install Isaac Lab with isaac_lab\setup.ps1 install or set UAV_ISAAC_VENV.' }
    throw 'Run setup\planar.ps1 setup or set UAV_PLANAR_VENV to a Python 3.11 or 3.12 virtual environment with the flight extra.'
}
