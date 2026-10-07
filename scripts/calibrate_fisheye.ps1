param(
    [ValidateSet('Detail','Balanced','Fast','MaxSource')][string]$Profile='Detail',
    [ValidateRange(3,30)][int]$Cols=9,
    [ValidateRange(3,30)][int]$Rows=6,
    [double]$SquareMm=25,
    [int]$Device=0,
    [ValidateSet('dshow','msmf','any')][string]$Backend='dshow',
    [string[]]$Images,
    [string]$MakeBoard,
    [string]$Output,
    [string]$Session,
    [ValidateSet(2,4)][int]$FitOrder=2,
    [double]$ThetaMaxDeg=105,
    [double]$ValidRadius=0
)
$ErrorActionPreference='Stop'
$root=Split-Path -Parent $PSScriptRoot
Set-Location -LiteralPath $root
$localPython=Join-Path $root '.tools/python'
if(Test-Path -LiteralPath $localPython) { $env:PYTHONPATH=$localPython+[IO.Path]::PathSeparator+$env:PYTHONPATH }
if($Images -and $MakeBoard) { throw 'Choose either -Images or -MakeBoard.' }
if($SquareMm -le 0 -or [double]::IsNaN($SquareMm) -or [double]::IsInfinity($SquareMm)) { throw 'SquareMm must be positive and finite.' }
if(-not (Get-Command py -ErrorAction SilentlyContinue)) { throw 'Install Python 3.13 and its py launcher, then: py -3.13 -m pip install numpy opencv-python' }
& py -3.13 -c 'import cv2, numpy; print(cv2.__version__, numpy.__version__)'
if($LASTEXITCODE -ne 0) { throw 'Missing Python dependencies. Run: py -3.13 -m pip install numpy opencv-python' }
$profileName=$Profile.ToLowerInvariant()
$settings=@{}
foreach($line in Get-Content -LiteralPath ('config/'+$profileName+'.cfg')) {
    if($line -match '^\s*(source_width|source_height|source_fps)\s*=\s*([0-9.]+)') { $settings[$Matches[1]]=$Matches[2] }
}
if(-not $Output) { $Output='config/lens-'+$profileName+'.cfg' }
$invariant=[Globalization.CultureInfo]::InvariantCulture
$toolArgs=@('tools/calibrate_fisheye.py','--cols',"$Cols",'--rows',"$Rows",'--square-mm',$SquareMm.ToString($invariant),
    '--width',$settings['source_width'],'--height',$settings['source_height'],'--fps',$settings['source_fps'],
    '--device',"$Device",'--backend',$Backend,'--output',$Output,'--fit-order',"$FitOrder",
    '--theta-max-deg',$ThetaMaxDeg.ToString($invariant),'--valid-radius',$ValidRadius.ToString($invariant),
    '--initial-config','config/default.cfg')
if($Session) { $toolArgs+=@('--session',$Session) }
if($Images) { $toolArgs+='--images'; $toolArgs+=$Images }
elseif($MakeBoard) { $toolArgs+=@('--make-board',$MakeBoard) }
else {
    # Only user-invoked live collection needs the camera. Offline analysis and
    # printable board generation do not interrupt an active demo.
    $exe=Join-Path $root 'build/imu_fisheye.exe'
    foreach($demoProcess in @(Get-Process imu_fisheye -ErrorAction SilentlyContinue)) {
        if($demoProcess.Path -ne $exe) { continue }
        $timer=[Diagnostics.Stopwatch]::StartNew()
        while(-not $demoProcess.HasExited -and $timer.ElapsedMilliseconds -lt 8000) {
            $demoProcess.Refresh()
            if($demoProcess.HasExited) { break }
            $demoProcess.CloseMainWindow() | Out-Null
            $remaining=8000-[int]$timer.ElapsedMilliseconds
            if($remaining -gt 0 -and $demoProcess.WaitForExit([Math]::Min(200,$remaining))) { break }
        }
        if(-not $demoProcess.HasExited) { throw 'Close this workspace demo manually before camera calibration.' }
    }
    Write-Host ('Lens calibration '+$Profile+': '+$settings['source_width']+'x'+$settings['source_height'])
    Write-Host ('Board INNER corners: '+$Cols+'x'+$Rows+'; physical square side '+$SquareMm+' mm')
    Write-Host 'Hold board still, then SPACE to save. Move/tilt between views, cover edges. Collect 20-35 views.'
    Write-Host 'C fits and exits. ESC retains images without changing lens configuration.'
}
& py -3.13 @toolArgs
exit $LASTEXITCODE
