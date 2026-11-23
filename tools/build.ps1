param(
  [ValidateSet('integrated','map-only','ball-only','task1','task2','task3')]
  [string]$Target = 'integrated',
  [string]$KeilRoot = 'D:\Keil_v5'
)
$ErrorActionPreference = 'Stop'
$repo = Split-Path $PSScriptRoot -Parent
$uv4 = Join-Path $KeilRoot 'UV4\UV4.exe'
if (!(Test-Path -LiteralPath $uv4)) { throw "Keil not found: $uv4. Pass -KeilRoot." }
$targets = @{
  'integrated' = @('firmware/integrated/MDK-ARM/gongkesai.uvprojx','gongkesai')
  'map-only' = @('firmware/route-variants/MDK-ARM/gongkesai_route_variants.uvprojx','R41_MapOnly')
  'ball-only' = @('firmware/route-variants/MDK-ARM/gongkesai_route_variants.uvprojx','R41_BallOnly')
  'task1' = @('standalone/task1/小车/MDK-ARM/任务1_YOLO逐球.uvprojx','task1_return_b')
  'task2' = @('standalone/task2/小车/MDK-ARM/任务二大靶_M1M2_V2.uvprojx','task2_m1_m2_v2')
  'task3' = @('standalone/task3/小车/MDK-ARM/Task three.uvprojx','Task three')
}
$entry = $targets[$Target]
$project = Join-Path $repo $entry[0]
$logDir = Join-Path $repo 'docs/validation'
New-Item -ItemType Directory -Force -Path $logDir | Out-Null
$log = Join-Path $logDir ("keil-$Target.log")
$arguments = @('-r', ('"' + $project + '"'), '-t', ('"' + $entry[1] + '"'), '-o', ('"' + $log + '"'))
$process = Start-Process -FilePath $uv4 -ArgumentList $arguments -WindowStyle Hidden -PassThru -Wait
if (Test-Path -LiteralPath $log) { Get-Content -LiteralPath $log -Tail 12 }
if ($process.ExitCode -gt 1) { throw "Keil build failed, exit $($process.ExitCode). See $log" }
if (!(Test-Path -LiteralPath $log) -or (Get-Content -LiteralPath $log -Raw) -notmatch '0 Error\(s\)') {
  throw "Keil did not report a successful build. See $log"
}
