param([switch]$CameraLinkTest,[switch]$LaserCalibration)
$ErrorActionPreference='Stop'
if ($CameraLinkTest -and $LaserCalibration) { throw 'Select one diagnostic build' }
$root=Split-Path $PSScriptRoot -Parent
$projectName=if($CameraLinkTest){'uart5_ok_test.uvprojx'}else{'任务二大靶_M1M2_V2.uvprojx'}
$hexPath=if($CameraLinkTest){'MDK-ARM/uart5_ok_test/task2_uart5_ok_test.hex'}else{'MDK-ARM/build/task2_m1_m2_v2.hex'}
$logName=if($CameraLinkTest){'ok-test-artifact-check.log'}else{'artifact-check.log'}
if ($LaserCalibration) {
  $hexPath='MDK-ARM/laser_calibration/task2_laser_calibration.hex'
  $logName='laser-calibration-artifact-check.log'
}
[xml]$p=Get-Content -LiteralPath "$root/MDK-ARM/$projectName" -Raw
$files=@($p.SelectNodes('//Groups/Group/Files/File'))
foreach($f in $files){
  $full=[IO.Path]::GetFullPath((Join-Path "$root/MDK-ARM" $f.FilePath))
  if(-not $full.StartsWith($root+[IO.Path]::DirectorySeparatorChar,[StringComparison]::OrdinalIgnoreCase) -or -not (Test-Path -LiteralPath $full)){throw "External/missing source: $full"}
  if($f.FilePath -match 'task1_|chassis_motion|drivebase|arm_motor_release'){throw "Unexpected task1/chassis entry: $full"}
}
$base=0L;$data=@{};$eof=$false
foreach($line in Get-Content -LiteralPath "$root/$hexPath"){
  if($eof -or -not $line.StartsWith(':')){throw 'Invalid HEX record'}
  $b=@();for($i=1;$i -lt $line.Length;$i+=2){$b+=[Convert]::ToByte($line.Substring($i,2),16)}
  if($b.Count -ne $b[0]+5 -or (($b | Measure-Object -Sum).Sum % 256)-ne 0){throw 'HEX length/checksum failure'}
  if($b[3]-eq 4){$base=(256L*$b[4]+$b[5])*65536L}
  elseif($b[3]-eq 0){for($i=0;$i -lt $b[0];$i++){
    $a=$base+256L*$b[1]+$b[2]+$i
    if($a -lt 0x08000000L -or $a -ge 0x08100000L -or $data.ContainsKey($a)){throw 'HEX flash range/overlap'}
    $data[$a]=$b[4+$i]
  }}elseif($b[3]-eq 1){$eof=$true}elseif($b[3]-ne 5){throw 'Unsupported HEX record'}
}
if(-not $eof -or $data.Count -lt 1024){throw 'Incomplete HEX'}
$sp=0L;$pc=0L
for($i=0;$i -lt 4;$i++){$sp+=[long]$data[0x08000000L+$i]*[long][math]::Pow(256,$i);$pc+=[long]$data[0x08000004L+$i]*[long][math]::Pow(256,$i)}
if($sp -lt 0x20000000L -or $sp -gt 0x20020000L -or $sp%8 -ne 0 -or $pc%2 -ne 1 -or $pc -lt 0x08000001L -or $pc -ge 0x08100000L){throw 'Invalid vector table'}
"PASS $($files.Count) local sources; HEX $($data.Count) bytes checksum/range/EOF; SP=0x$($sp.ToString('X8')), Reset=0x$($pc.ToString('X8'))" | Tee-Object -FilePath "$root/docs/$logName"
