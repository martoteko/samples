# Builds both applications on Windows, from any PowerShell. Usage: .\build.ps1 [WMX3 directory]
# Needs Rust (x86_64-pc-windows-msvc), CMake and Visual Studio with "Desktop development with C++".
param([string]$Sdk = $env:WMX3_ROOT)
$ErrorActionPreference = 'Stop'

if (-not $Sdk) {
    $found = @('WMX3_37u0', 'WMX3' | ForEach-Object { "$env:ProgramFiles\SoftServo\$_" } |
        Where-Object { Test-Path "$_\include\WMX3Api.h" })
    if (-not $found) { throw 'WMX3 not found. Pass its directory: .\build.ps1 <WMX3 directory>' }
    $Sdk = $found[0]
}
if (-not (Test-Path "$Sdk\include\WMX3Api.h")) { throw "WMX3 not found: $Sdk" }
Write-Host "WMX3: $Sdk"

# Like the "x64 Developer PowerShell": puts link.exe, cl.exe and the Windows SDK on the path.
if (-not (Get-Command link.exe -ErrorAction SilentlyContinue) -or $env:VSCMD_ARG_TGT_ARCH -ne 'x64') {
    $vswhere = "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe"
    $vs = if (Test-Path $vswhere) {
        & $vswhere -latest -prerelease -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
    }
    if (-not $vs) {
        throw 'Visual C++ not found. In the Visual Studio Installer, add "Desktop development with C++".'
    }
    Write-Host "Visual Studio: $vs"
    cmd.exe /d /c "`"$vs\VC\Auxiliary\Build\vcvars64.bat`" >nul && set" | ForEach-Object {
        if ($_ -match '^([^=]+)=(.*)$') { Set-Item -LiteralPath "env:$($Matches[1])" -Value $Matches[2] }
    }
    if (-not (Get-Command link.exe -ErrorAction SilentlyContinue)) { throw 'vcvars64.bat did not provide link.exe' }
}

function Run([string]$Program, [string[]]$Arguments) {
    if (-not (Get-Command $Program -ErrorAction SilentlyContinue)) { throw "$Program not found" }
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
Write-Host 'Built. Next: python check.py'
