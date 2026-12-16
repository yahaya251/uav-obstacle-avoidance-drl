#Requires -Version 7.0
# Optional Windows ground station. Extract only the application, without running
# either installer, adding shortcuts, installing drivers or changing the registry.
[CmdletBinding()]
param([string]$ArchiveDirectory)

$ErrorActionPreference = 'Stop'
if (-not $IsWindows -or $env:PROCESSOR_ARCHITECTURE -ne 'AMD64') {
    throw 'Use 64-bit PowerShell on x64 Windows.'
}
$local = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..\..\..\.windows'))
$target = Join-Path $local 'qgc'
$executable = Join-Path $target 'bin\QGroundControl.exe'
if (Test-Path -LiteralPath $executable -PathType Leaf) {
    Write-Host "QGroundControl is already available at $executable"
    return
}
if (Test-Path -LiteralPath $target) { throw "Existing incomplete directory preserved: $target" }
$downloads = Join-Path $local 'downloads\qgc-v5.1.5'
[void][IO.Directory]::CreateDirectory($downloads)

function Get-ReleaseFile([string]$Url, [string]$Digest) {
    $name = [IO.Path]::GetFileName($Url)
    if ($ArchiveDirectory) {
        $path = Join-Path $ArchiveDirectory $name
    } else {
        $path = Join-Path $downloads $name
        if (!(Test-Path -LiteralPath $path -PathType Leaf) -or (Get-FileHash -LiteralPath $path).Hash -ne $Digest) {
            Write-Host "Downloading $name"
            & "$env:SystemRoot\System32\curl.exe" --fail --location --silent --show-error --retry 3 --proto '=https' --output $path $Url
            if ($LASTEXITCODE) { throw "Download failed for $name. Rerun setup to retry." }
        }
    }
    if ((Get-FileHash -LiteralPath $path -Algorithm SHA256).Hash -ne $Digest) { throw "SHA-256 mismatch for $name" }
    return (Get-Item -LiteralPath $path).FullName
}

$qgc = Get-ReleaseFile 'https://github.com/mavlink/qgroundcontrol/releases/download/v5.1.5/QGroundControl-installer-AMD64.exe' '5c3435932446461f5bee5b6d2fe9ef977ca9b471eeb894e26e6b9209f09d0374'
$release = 'https://github.com/ip7z/7zip/releases/download/26.06'
$reader = Get-ReleaseFile "$release/7zr.exe" 'e80db2dad715a6c5adabe292d31ed54e11f4e9b99ca349827b50573b175891bc'
$archive = Get-ReleaseFile "$release/7z2606-x64.exe" '9b697f65ecc2d9b0152f5ee96d72dde522a7827690349d9307935dacf40f42ec'
$stage = Join-Path $downloads ([guid]::NewGuid().ToString('N'))
$app = Join-Path $stage 'app'
& $reader x $archive "-o$stage" '7z.exe' '7z.dll'
if ($LASTEXITCODE) { throw 'Could not extract the verified archive reader.' }
& "$stage\7z.exe" x $qgc "-o$app" 'bin' 'etc' 'lib' 'libexec' 'plugins' 'qml' 'translations' '-x!bin\vc_redist.x64.exe'
if ($LASTEXITCODE) { throw 'Could not extract QGroundControl.' }
foreach ($file in 'bin\QGroundControl.exe', 'bin\Qt6Core.dll', 'plugins\platforms\qwindows.dll') {
    if (!(Test-Path -LiteralPath (Join-Path $app $file) -PathType Leaf)) { throw "Missing $file in QGroundControl" }
}
[IO.Directory]::Move($app, $target)
Write-Host "Ready: $executable"
