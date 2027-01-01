# Builds both applications on Windows. Usage: .\build.ps1 [WMX3 directory]
# Needs Rust (x86_64-pc-windows-msvc), CMake and Visual Studio 2022 with C++.
param([string]$Sdk = $(if ($env:WMX3_ROOT) { $env:WMX3_ROOT } else { "$env:ProgramFiles\SoftServo\WMX3" }))
$ErrorActionPreference = 'Stop'
if (-not (Test-Path "$Sdk\include\WMX3Api.h")) { throw "WMX3 not found: $Sdk" }
function Run([string]$Program, [string[]]$Arguments) {
    & $Program @Arguments
    if ($LASTEXITCODE -ne 0) { throw "$Program failed: $LASTEXITCODE" }
}
$before = $env:WMX3_ROOT
Push-Location $PSScriptRoot
try {
    $env:WMX3_ROOT = $Sdk
    Run cargo @('test')
    Run cargo @('build', '--release', '--features', 'wmx3')
    Run cmake @('-S', 'machine', '-B', 'build/machine', '-A', 'x64', "-DWMX3_ROOT=$($Sdk -replace '\\', '/')")
    Run cmake @('--build', 'build/machine', '--config', 'Release')
} finally {
    $env:WMX3_ROOT = $before
    Pop-Location
}
