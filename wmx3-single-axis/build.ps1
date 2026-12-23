param(
    [string]$Wmx3Sdk = 'C:\Program Files\SoftServo\WMX3',
    [string]$OutputDirectory = (Join-Path $PSScriptRoot 'build')
)

$ErrorActionPreference = 'Stop'
if (-not (Get-Command cl.exe -ErrorAction SilentlyContinue)) {
    throw 'Run from an x64 Visual Studio Developer PowerShell.'
}
if ($env:VSCMD_ARG_TGT_ARCH -ne 'x64') {
    throw 'Select the x64 target architecture in the Developer PowerShell.'
}
$include = Join-Path $Wmx3Sdk 'Include'
$lib = Join-Path $Wmx3Sdk 'Lib'
foreach ($file in 'Include/WMX3Api.h', 'Lib/IMDll.dll', 'Lib/CoreMotionApi.lib') {
    if (-not (Test-Path -LiteralPath (Join-Path $Wmx3Sdk $file))) {
        throw "Missing WMX3 SDK file: $file"
    }
}
$out = (New-Item -ItemType Directory -Path $OutputDirectory -Force).FullName
$source = Join-Path $PSScriptRoot 'motion.cpp'
& cl.exe /nologo /EHsc /std:c++17 "/I$include" "/Fo$out\motion.obj" "/Fe$out\motion.exe" $source /link /STACK:4194304 "/LIBPATH:$lib" WMX3Api.lib CoreMotionApi.lib AdvancedMotionApi.lib IOApi.lib EventApi.lib LogApi.lib IMDll.lib legacy_stdio_definitions.lib legacy_stdio_wide_specifiers.lib
if ($LASTEXITCODE -ne 0) { throw "Build failed with exit code $LASTEXITCODE" }
Copy-Item -LiteralPath (Join-Path $lib 'IMDll.dll') -Destination $out
