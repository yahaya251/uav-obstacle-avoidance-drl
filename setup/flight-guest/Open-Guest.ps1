#Requires -Version 7.0
[CmdletBinding()]
param([switch]$Check, [switch]$NonInteractive)
$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest
. (Join-Path $PSScriptRoot 'Guest.ps1')
if ($Check) {
    $null = Get-FlightGuestConfig
    Write-Host 'Local SSH tools and configuration files found. VM state and host identity have not been tested.'
} else {
    Start-FlightGuest
}
