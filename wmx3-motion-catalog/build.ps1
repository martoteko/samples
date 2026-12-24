param(
    [string]$Wmx3Sdk = 'C:\Program Files\SoftServo\WMX3_37u0',
    [string]$OutputDirectory = (Join-Path $PSScriptRoot 'build'),
    [string[]]$Experiments = (Get-ChildItem (Join-Path $PSScriptRoot '*.cpp') -Exclude main.cpp).Name
)

$ErrorActionPreference = 'Stop'
if (-not (Get-Command cl.exe -ErrorAction SilentlyContinue) -or $env:VSCMD_ARG_TGT_ARCH -ne 'x64') {
    throw 'Run from an x64 Visual Studio Developer PowerShell.'
}
$lib = Join-Path $Wmx3Sdk 'Lib'
if (-not (Test-Path -LiteralPath (Join-Path $lib 'IMDll.dll'))) { throw "WMX3 SDK not found: $Wmx3Sdk" }
$out = (New-Item -ItemType Directory -Path $OutputDirectory -Force).FullName
$sources = @('main.cpp') + $Experiments | ForEach-Object { Join-Path $PSScriptRoot $_ }
& cl.exe /nologo /MP /EHsc /std:c++17 "/I$(Join-Path $Wmx3Sdk 'Include')" "/Fo$out\" "/Fe$out\motion.exe" $sources /link /STACK:8388608 "/LIBPATH:$lib" WMX3Api.lib CoreMotionApi.lib AdvancedMotionApi.lib ApiBufferApi.lib EventApi.lib IOApi.lib CompensationApi.lib CyclicBufferApi.lib UserMemoryApi.lib LogApi.lib IMDll.lib legacy_stdio_definitions.lib legacy_stdio_wide_specifiers.lib
if ($LASTEXITCODE -ne 0) { throw "Build failed with exit code $LASTEXITCODE" }
Copy-Item -LiteralPath (Join-Path $lib 'IMDll.dll') -Destination $out
