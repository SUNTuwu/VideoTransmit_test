param(
    [double]$Seconds=0,
    [ValidateSet('Detail','Balanced','Fast','MaxSource')][string]$Profile='Detail',
    [switch]$Synthetic,
    [switch]$Validation,
    [switch]$NoRawPreview,
    [switch]$Uncapped
)
$ErrorActionPreference='Stop'
$root=Split-Path -Parent $PSScriptRoot
$env:PATH='C:\msys64\mingw64\bin;'+$env:PATH
Set-Location -LiteralPath $root
$demoArgs=@('--seconds',"$Seconds",'--config','config/default.cfg')
$profileConfig='config/'+$Profile.ToLowerInvariant()+'.cfg'
$demoArgs+=@('--config',$profileConfig)
$latencyConfig='config/latency-'+$Profile.ToLowerInvariant()+'.cfg'
if(Test-Path -LiteralPath $latencyConfig) { $demoArgs+=@('--config',$latencyConfig) }
elseif($Profile -eq 'Fast' -and (Test-Path -LiteralPath 'config/latency.cfg')) { $demoArgs+=@('--config','config/latency.cfg') }
if($Synthetic){$demoArgs+='--synthetic'}
if($Validation){$demoArgs+='--validation'}
if($NoRawPreview){$demoArgs+='--no-raw-preview'}
if($Uncapped){$demoArgs+='--uncapped'}
& (Join-Path $root 'build/imu_fisheye.exe') @demoArgs
exit $LASTEXITCODE
