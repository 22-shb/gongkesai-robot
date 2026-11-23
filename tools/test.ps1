param(
  [ValidateSet('integrated','variants','task1','task2','task3','vision-task2','vision-task3','all')]
  [string]$Suite='integrated',
  [string]$Python='python',
  [string]$Compiler='gcc'
)
$ErrorActionPreference='Stop'
$repo=Split-Path $PSScriptRoot -Parent
$suites=if($Suite -eq 'all'){@('integrated','variants','task1','task2','task3','vision-task2','vision-task3')}else{@($Suite)}
foreach($name in $suites) {
  Write-Output "Running $name"
  switch($name) {
    'integrated' { & "$repo/firmware/integrated/tests/run-host-tests.ps1" -Compiler $Compiler }
    'task1' { & "$repo/standalone/task1/小车/tests/run-yolo-tests.ps1" -Compiler $Compiler -Python $Python }
    'task2' { & "$repo/standalone/task2/小车/tests/run-tests.ps1" -Compiler $Compiler }
    'task3' { & "$repo/standalone/task3/小车/tests/run-tests.ps1" -Compiler $Compiler }
    'variants' {
      Push-Location "$repo/firmware/route-variants"
      try {
        New-Item -ItemType Directory -Force 'tmp/host-regression' | Out-Null
        $sources=@('tests/route_variants_smoke.c','Core/Src/map_path.c','Core/Src/chassis_task1.c','Core/Src/arc_control.c','Core/Src/turn_control.c','Core/Src/chassis_motion.c','Core/Src/zdt_x42s.c','Core/Src/drivebase.c','Core/Src/imu.c','Core/Src/motion_control.c')
        foreach($mode in @('MapOnly','BallOnly')) {
          $defines=@('-DCHASSIS_ROUTE_R41=1','-DTASK1_SKIP_POST_TURN_LEFT=1')
          if($mode -eq 'MapOnly'){$defines+='-DR41_ROUTE_ONLY=1'}else{$defines+=@('-DR41_BALL_ONLY=1','-DTASK1_ROUTE_YOLO=1')}
          $exe="tmp/host-regression/route_$mode.exe"
          & $Compiler '-std=c11' '-Wall' '-Wextra' '-Werror' @defines '-Itests/mocks' '-ICore/Inc' @sources '-lm' '-o' $exe
          if($LASTEXITCODE -ne 0){throw "$mode compile failed"}
          & "./$exe"
          if($LASTEXITCODE -ne 0){throw "$mode test failed"}
        }
        $exe='tmp/host-regression/ball_required.exe'
        & $Compiler '-std=c11' '-Wall' '-Wextra' '-Werror' '-DR41_BALL_ONLY=1' '-DTIM_CHANNEL_1=0' '-DTIM_CHANNEL_2=4' '-Itests/mocks' '-ICore/Inc' '-IApp/Task1' 'tests/ball_required_smoke.c' 'App/Task1/task1_direct_sequence.c' '-o' $exe
        if($LASTEXITCODE -ne 0){throw 'BALL2 compile failed'}
        & "./$exe"
        if($LASTEXITCODE -ne 0){throw 'BALL2 no-ball test failed'}
      } finally {Pop-Location}
    }
    {$_ -in 'vision-task2','vision-task3'} {
      $taskFolder=if($name -eq 'vision-task2'){'task2'}else{'task3'}
      if($taskFolder -eq 'task3' -and !(Test-Path "$repo/standalone/task3/小车/tests/output/record-wire.bin")) {
        & "$repo/standalone/task3/小车/tests/run-tests.ps1" -Compiler $Compiler
      }
      Push-Location "$repo/standalone/$taskFolder/视觉"
      $oldEncoding=$env:PYTHONIOENCODING
      $oldUtf8=$env:PYTHONUTF8
      try {
        $env:PYTHONIOENCODING='utf-8'
        $env:PYTHONUTF8='1'
        & $Python '-B' '-m' 'unittest' 'discover' '-s' 'tests'
        if($LASTEXITCODE -ne 0){throw "$name tests failed"}
      } finally { $env:PYTHONIOENCODING=$oldEncoding; $env:PYTHONUTF8=$oldUtf8; Pop-Location }
    }
  }
  # Existing scripts throw on real failures; negative compiler probes can leave 1.
  $global:LASTEXITCODE=0
  Write-Output "$name PASS"
}
