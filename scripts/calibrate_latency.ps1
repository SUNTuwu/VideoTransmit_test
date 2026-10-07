param(
    [double]$Seconds=20,
    [ValidateSet('Detail','Balanced','Fast','MaxSource')][string]$Profile='Detail',
    [switch]$Interactive,
    [string]$LensConfig=''
)
$ErrorActionPreference='Stop'
$root=Split-Path -Parent $PSScriptRoot
$env:PATH='C:\msys64\mingw64\bin;'+$env:PATH
Set-Location -LiteralPath $root
$profileName=$Profile.ToLowerInvariant()
$lensFile=if($LensConfig) { $LensConfig } else { 'config/lens-'+$profileName+'.cfg' }
if($LensConfig -and -not (Test-Path -LiteralPath $lensFile)) { throw "Lens config not found: $lensFile" }
$intrinsicsFile=if(Test-Path -LiteralPath $lensFile) { $lensFile } else { 'config/default.cfg' }
$localPython=Join-Path $root '.tools/python'
if(Test-Path -LiteralPath $localPython) { $env:PYTHONPATH=$localPython+[IO.Path]::PathSeparator+$env:PYTHONPATH }
$stamp=[DateTime]::UtcNow.ToString('yyyyMMddTHHmmssZ')
$prefix='artifacts/sync-'+$profileName+'-'+$stamp
$exe=Join-Path $root 'build/imu_fisheye.exe'
if($Interactive) {
    $Host.UI.RawUI.WindowTitle='IMU Camera Time Calibration - '+$Profile
    Write-Host ('Profile: '+$Profile+' | recording '+$Seconds+' seconds')
    Get-Content ('config/'+$profileName+'.cfg') | Where-Object { $_ -match '^(source_|output_|display_)' } | Write-Host
    Write-Host ''
    Write-Host 'Try the preview first. Aim at a bright, textured, stationary scene.'
    Write-Host 'After recording starts: hold still 2 seconds, then rotate camera + IMU together.'
    Write-Host 'Make 5-8 moderate left/right and up/down turns, with irregular pauses.'
    Read-Host 'Press ENTER when ready to stop preview and START calibration' | Out-Null
}
# Only close this workspace's demo, releasing its camera and serial handles.
foreach($demoProcess in @(Get-Process imu_fisheye -ErrorAction SilentlyContinue)) {
    if($demoProcess.Path -eq $exe) {
        $closeTimer=[Diagnostics.Stopwatch]::StartNew()
        while(-not $demoProcess.HasExited -and $closeTimer.ElapsedMilliseconds -lt 8000) {
            # The raw camera window may be selected first. Refresh invalidates
            # MainWindowHandle so the next pass can close the remaining view.
            $demoProcess.Refresh()
            if($demoProcess.HasExited) { break }
            $demoProcess.CloseMainWindow() | Out-Null
            $remaining=8000-[int]$closeTimer.ElapsedMilliseconds
            if($remaining -gt 0 -and $demoProcess.WaitForExit([Math]::Min(200,$remaining))) { break }
        }
        if(-not $demoProcess.HasExited) { throw 'Preview did not close; please close it before calibration.' }
    }
}
Write-Host 'Starting recorder. Keep still until the first 2 seconds have elapsed.'
& (Join-Path $root 'build/imu_fisheye.exe') --config config/default.cfg --config ('config/'+$profileName+'.cfg') --record-sync $prefix --seconds $Seconds
if($LASTEXITCODE -ne 0){throw 'Recording failed'}
py -3.13 tools/align_latency.py $prefix --config $intrinsicsFile --output ('config/latency-'+$profileName+'.cfg')
$analysisExit=$LASTEXITCODE
if($Interactive) {
    if($analysisExit -eq 0) { Write-Host 'Calibration accepted. Restarting preview with the measured delay.' -ForegroundColor Green }
    else { Write-Host 'Calibration rejected. No measured setting was changed. Check the report and retry.' -ForegroundColor Yellow }
    Write-Host ('Report: '+$prefix+'.latency.json')
    $previewArgs=@('--config','config/default.cfg','--config',('config/'+$profileName+'.cfg'))
    if(Test-Path -LiteralPath $lensFile) { $previewArgs+=@('--config',$lensFile) }
    $latencyFile='config/latency-'+$profileName+'.cfg'
    if(Test-Path -LiteralPath $latencyFile) { $previewArgs+=@('--config',$latencyFile) }
    Start-Process -FilePath $exe -ArgumentList $previewArgs -WorkingDirectory $root -WindowStyle Hidden | Out-Null
    Write-Host 'Preview restarted. Hold camera + IMU still for at least 2 seconds.'
    Read-Host 'Press ENTER to close this calibration console' | Out-Null
}
exit $analysisExit
