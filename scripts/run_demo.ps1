param(
    [double]$Seconds=0,
    [ValidateSet('Detail','Balanced','Fast','MaxSource')][string]$Profile='Detail',
    [switch]$Synthetic,
    [switch]$Validation,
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
$demoArgs=@('--seconds',"$Seconds",'--config','config/default.cfg')
$profileConfig='config/'+$Profile.ToLowerInvariant()+'.cfg'
$demoArgs+=@('--config',$profileConfig)
$lensFile=if($LensConfig) { $LensConfig } else { 'config/lens-'+$Profile.ToLowerInvariant()+'.cfg' }
if($LensConfig -and -not (Test-Path -LiteralPath $lensFile)) { throw "Lens config not found: $lensFile" }
if(Test-Path -LiteralPath $lensFile) { $demoArgs+=@('--config',$lensFile) }
$latencyConfig='config/latency-'+$Profile.ToLowerInvariant()+'.cfg'
if(Test-Path -LiteralPath $latencyConfig) { $demoArgs+=@('--config',$latencyConfig) }
elseif($Profile -eq 'Fast' -and (Test-Path -LiteralPath 'config/latency.cfg')) { $demoArgs+=@('--config','config/latency.cfg') }
if($Synthetic){$demoArgs+='--synthetic'}
if($Validation){$demoArgs+='--validation'}
if($NoRawPreview){$demoArgs+='--no-raw-preview'}
if($Uncapped){$demoArgs+='--uncapped'}
if($RenderHz -gt 0){$demoArgs+=@('--render-hz',"$RenderHz")}
if($PredictionMs -ge 0){$demoArgs+=@('--prediction-ms',"$PredictionMs")}
if($Brightness -ge 0){$demoArgs+=@('--brightness',"$Brightness")}
& (Join-Path $root 'build/imu_fisheye.exe') @demoArgs
exit $LASTEXITCODE
