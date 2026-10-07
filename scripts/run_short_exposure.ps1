param(
    [double]$ExposureMs=5,
    [int]$Gain=15,
    [switch]$NoRawPreview,
    [switch]$Uncapped
)
$ErrorActionPreference='Stop'
$root=Split-Path -Parent $PSScriptRoot
$env:PATH='C:\msys64\mingw64\bin;'+$env:PATH
Set-Location -LiteralPath $root
# The controller prints the actual supported exposure and verifies every write.
& (Join-Path $root 'build/camera_controls.exe') --exposure-ms $ExposureMs --gain $Gain
if($LASTEXITCODE -ne 0) { throw 'Camera exposure/gain update failed.' }
& (Join-Path $PSScriptRoot 'run_demo.ps1') -Profile Detail -NoRawPreview:$NoRawPreview -Uncapped:$Uncapped
exit $LASTEXITCODE
