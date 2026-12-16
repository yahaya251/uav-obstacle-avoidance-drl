#Requires -Version 5.1
[CmdletBinding()]
param(
    [ValidateSet('Tools','Replay','Full','Check')][string]$Mode = 'Full',
    [string]$ArchiveDirectory,
    [switch]$QGroundControl,
    [switch]$Ubuntu
)
$ErrorActionPreference = 'Stop'
if ($Ubuntu -and $Mode -notin @('Replay','Full')) { throw 'Use -Ubuntu with Replay or Full.' }
$root = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..\..'))
$local = Join-Path $root '.windows'
if (-not [Environment]::Is64BitProcess -or $env:PROCESSOR_ARCHITECTURE -ne 'AMD64') {
    throw 'Run Setup-Windows.cmd on x64 Windows using a 64-bit command prompt.'
}
function Install-Tool([string]$Name, [string]$Exe, [string]$Url, [string]$Digest) {
    $target = Join-Path $local $Name
    $bin = Join-Path $target $Exe
    if (Test-Path -LiteralPath $bin -PathType Leaf) { return $bin }
    if ($Mode -eq 'Check') { throw "Missing $bin. Run Setup-Windows.cmd first." }
    if (Test-Path -LiteralPath $target) { throw "Incomplete directory $target. Preserve it and choose a clean checkout." }
    $downloads = Join-Path $local 'downloads'
    [void][IO.Directory]::CreateDirectory($downloads)
    $leaf = [IO.Path]::GetFileName($Url)
    if ($ArchiveDirectory) {
        $zip = Join-Path $ArchiveDirectory $leaf
    } else {
        $zip = Join-Path $downloads $leaf
        if (!(Test-Path -LiteralPath $zip -PathType Leaf) -or (Get-FileHash -LiteralPath $zip).Hash -ne $Digest) {
            Write-Host "Downloading $leaf"
            & "$env:SystemRoot\System32\curl.exe" --fail --location --silent --show-error --retry 3 --proto '=https' --output $zip $Url
            if ($LASTEXITCODE) { throw "Download failed for $leaf. Rerun setup to retry." }
        }
    }
    if ((Get-FileHash -Algorithm SHA256 -LiteralPath $zip).Hash -ne $Digest) { throw "SHA-256 mismatch for $leaf" }
    Add-Type -AssemblyName System.IO.Compression.FileSystem
    $unpack = Join-Path $downloads ([guid]::NewGuid().ToString('N'))
    [IO.Compression.ZipFile]::ExtractToDirectory((Get-Item -LiteralPath $zip).FullName, $unpack)
    if (!(Test-Path -LiteralPath (Join-Path $unpack $Exe) -PathType Leaf)) { throw "Missing $Exe in $leaf" }
    [IO.Directory]::Move($unpack, $target)
    return $bin
}
function Invoke-Checked([string]$Program, [string[]]$Arguments) {
    & $Program @Arguments
    if ($LASTEXITCODE) { throw "$Program failed with exit code $LASTEXITCODE." }
}
$pwsh = Install-Tool powershell pwsh.exe 'https://github.com/PowerShell/PowerShell/releases/download/v7.7.1/PowerShell-7.7.1-win-x64.zip' '8f4c3878c8da9a5a599c23294fd585ab3c4269a4ec140cf18b7904cdca132a48'
$env:UAV_UV = Install-Tool uv uv.exe 'https://github.com/astral-sh/uv/releases/download/0.13.10/uv-x86_64-pc-windows-msvc.zip' '297b3881fe1adfb922becc2c1613202abb41dc83ea5ff43d472aa087ca1f8683'
$env:UV_PYTHON_PREFERENCE = 'only-managed'
$env:UV_NO_MODIFY_PATH = '1'
$env:UV_HTTP_RETRIES = '3'
$env:POWERSHELL_TELEMETRY_OPTOUT = '1'
Invoke-Checked $pwsh @('-NoProfile','-Version')
Invoke-Checked $env:UAV_UV @('--version')
if ($QGroundControl) {
    if ($Mode -eq 'Check') { throw 'Use -QGroundControl with an installation mode.' }
    $options = @('-NoProfile','-File',(Join-Path $PSScriptRoot 'demo\Install-QGroundControl.ps1'))
    if ($ArchiveDirectory) { $options += @('-ArchiveDirectory',$ArchiveDirectory) }
    Invoke-Checked $pwsh $options
}
if ($Mode -eq 'Tools') { return }
Push-Location -LiteralPath $root
try {
    if ($Mode -eq 'Check') {
        Invoke-Checked $pwsh @('-NoProfile','-File','setup\windows\Run-Windows.ps1','-Mode','Check','-NonInteractive')
        return
    }
    Invoke-Checked $pwsh @('-NoProfile','-File','setup\planar.ps1','setup')
    if ($Mode -eq 'Full') {
        Invoke-Checked $pwsh @('-NoProfile','-File','isaac_lab\setup.ps1','install')
    }
    if ($Ubuntu) {
        $options = @('-NoProfile','-File','setup\flight-guest\Install-CleanGuest.ps1')
        if ($env:UAV_GUEST_HOME) { $options += @('-GuestHome',$env:UAV_GUEST_HOME) }
        Invoke-Checked $pwsh $options
    }
    Write-Host 'Windows dependencies ready. Use Check-Project.cmd to verify recorded flights.'
} finally { Pop-Location }
