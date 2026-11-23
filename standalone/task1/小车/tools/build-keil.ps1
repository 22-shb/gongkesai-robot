$ErrorActionPreference='Stop'
$sourceRoot=Split-Path $PSScriptRoot -Parent
$project=Join-Path $sourceRoot 'MDK-ARM/任务1_YOLO逐球.uvprojx'
$log=Join-Path $sourceRoot 'docs/keil-yolo-build.log'
$uv4Path='D:\Keil_v5\UV4\UV4.exe'
if(!(Test-Path -LiteralPath $uv4Path)) {$uv4Path='C:\Keil_v5\UV4\UV4.exe'}
if(!(Test-Path -LiteralPath $uv4Path)) {throw 'Set uv4Path to the installed Keil UV4.exe'}
$process=Start-Process -FilePath $uv4Path -ArgumentList @('-b',('"'+$project+'"'),'-t','task1_return_b','-o',('"'+$log+'"')) -WindowStyle Hidden -PassThru -Wait
Get-Content -LiteralPath $log -Tail 12
if($process.ExitCode -ne 0) {throw "Keil failed: $($process.ExitCode)"}
