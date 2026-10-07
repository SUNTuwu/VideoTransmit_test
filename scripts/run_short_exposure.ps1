param(
    [double]$ExposureMs=5,
    [int]$Gain=15,
    [switch]$NoRawPreview,
    [switch]$Uncapped,
    [ValidateRange(0,500)][double]$RenderHz=0,
    [string]$LensConfig='',
    [ValidateRange(-1,100)][double]$PredictionMs=-1,
    [ValidateRange(-1,16)][double]$Brightness=-1
)
$ErrorActionPreference='Stop'
$root=Split-Path -Parent $PSScriptRoot
$env:PATH='C:\msys64\mingw64\bin;'+$env:PATH
Set-Location -LiteralPath $root
# The controller prints the actual supported exposure and verifies every write.
& (Join-Path $root 'build/camera_controls.exe') --exposure-ms $ExposureMs --gain $Gain
if($LASTEXITCODE -ne 0) { throw 'Camera exposure/gain update failed.' }
& (Join-Path $PSScriptRoot 'run_demo.ps1') -Profile Detail -NoRawPreview:$NoRawPreview -Uncapped:$Uncapped -RenderHz $RenderHz -LensConfig $LensConfig -PredictionMs $PredictionMs -Brightness $Brightness
exit $LASTEXITCODE
