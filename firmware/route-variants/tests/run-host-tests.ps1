param([string]$Compiler = 'gcc', [int]$ExpectedCommissioningStepCount = 14)
$ErrorActionPreference = 'Stop'
$projectDir = Split-Path $PSScriptRoot -Parent
$outputDir = Join-Path $projectDir 'tmp\host-regression'
New-Item -ItemType Directory -Path $outputDir -Force | Out-Null
$suites = @(
  @('arm_chassis_sequence', 'tests/arm_chassis_sequence_smoke.c', 'Core/Src/arm_chassis_sequence.c'),
  @('arm_button', 'tests/arm_button_smoke.c', 'Core/Src/arm_button.c'),
  @('arm_taught_move', 'tests/arm_taught_move_smoke.c', 'Core/Src/arm_action1.c', 'Core/Src/zdt_x42s.c'),
  @('qr_wait', 'tests/qr_wait_smoke.c', 'Core/Src/qr_wait.c'),
  @('arm_motor_release', 'tests/arm_motor_release_smoke.c', 'Core/Src/arm_motor_release.c', 'Core/Src/zdt_x42s.c'),
  @('arm_motor_test', 'tests/arm_motor_test_smoke.c', 'Core/Src/arm_motor_test.c', 'Core/Src/zdt_x42s.c'),
  @('arm_motor', 'tests/arm_motor_smoke.c', 'Core/Src/arm_motor.c', 'Core/Src/zdt_x42s.c'),
  @('bno085_rvc', 'tests/bno085_rvc_smoke.c', 'Core/Src/bno085_rvc.c'),
  @('arc_control', 'tests/arc_control_smoke.c', 'Core/Src/arc_control.c'),
  @('turn_control', 'tests/turn_control_smoke.c', 'Core/Src/turn_control.c'),
  @('zdt_x42s', 'tests/zdt_x42s_smoke.c', 'Core/Src/zdt_x42s.c', 'Core/Src/chassis_motion.c'),
  @('navigation', 'tests/navigation_smoke.c', 'Core/Src/imu.c', 'Core/Src/motion_control.c'),
  @('diagonal_heading', 'tests/diagonal_heading_smoke.c', 'Core/Src/imu.c', 'Core/Src/motion_control.c'),
  @('straight_braking', 'tests/straight_braking_smoke.c', 'Core/Src/imu.c', 'Core/Src/motion_control.c'),
  @('route_executor', 'tests/route_executor_smoke.c', 'Core/Src/route_executor.c'),
  @('bno085_uart', 'tests/bno085_uart_smoke.c', 'Core/Src/bno085_uart.c', 'Core/Src/bno085_rvc.c'),
  @('map_path', 'tests/map_path_smoke.c', 'Core/Src/map_path.c', 'Core/Src/chassis_task1.c'),
  @('map_integration', 'tests/map_integration_smoke.c', 'Core/Src/map_path.c', 'Core/Src/chassis_task1.c', 'Core/Src/arc_control.c', 'Core/Src/turn_control.c', 'Core/Src/chassis_motion.c', 'Core/Src/zdt_x42s.c', 'Core/Src/drivebase.c', 'Core/Src/imu.c', 'Core/Src/motion_control.c')
)
Push-Location $projectDir
try {
  $servoExe = Join-Path $outputDir 'servo_pwm.exe'
  & $Compiler '-std=c11' '-Wall' '-Wextra' '-Werror' '-I' 'tests/servo_mocks' '-I' 'Core/Inc' 'tests/servo_pwm_smoke.c' 'Core/Src/servo_pwm.c' '-o' $servoExe
  if ($LASTEXITCODE -ne 0) { throw 'servo PWM compilation failed' }
  & $servoExe
  if ($LASTEXITCODE -ne 0) { throw 'servo PWM test failed' }
  $teachExe = Join-Path $outputDir 'arm_chassis_teach.exe'
  & $Compiler '-std=c11' '-Wall' '-Wextra' '-Werror' '-DARM_CHASSIS_TEACH_MODE=1' '-I' 'tests/mocks' '-I' 'Core/Inc' 'tests/arm_chassis_teach_smoke.c' 'Core/Src/arm_chassis_sequence.c' '-o' $teachExe
  if ($LASTEXITCODE -ne 0) { throw 'arm chassis teach compilation failed' }
  & $teachExe
  if ($LASTEXITCODE -ne 0) { throw 'arm chassis teach test failed' }
  $qrRouteExe = Join-Path $outputDir 'arm_chassis_qr_route.exe'
  & $Compiler '-std=c11' '-Wall' '-Wextra' '-Werror' '-DARM_CHASSIS_TEACH_MODE=1' '-DTASK1_ROUTE_YOLO=1' '-DTASK1_SKIP_POST_TURN_LEFT=1' '-I' 'tests/mocks' '-I' 'Core/Inc' '-I' 'App/Task1' 'tests/arm_chassis_teach_smoke.c' 'Core/Src/arm_chassis_sequence.c' '-o' $qrRouteExe
  if ($LASTEXITCODE -ne 0) { throw 'R41 QR route compilation failed' }
  & $qrRouteExe
  if ($LASTEXITCODE -ne 0) { throw 'R41 QR route test failed' }
  $task3RouteExe = Join-Path $outputDir 'arm_chassis_task3_route.exe'
  & $Compiler '-std=c11' '-Wall' '-Wextra' '-Werror' '-DARM_CHASSIS_TEACH_MODE=1' '-DTASK1_ROUTE_YOLO=1' '-DTASK1_SKIP_POST_TURN_LEFT=1' '-DTASK2_ROUTE_YOLO=1' '-DTASK3_ROUTE_YOLO=1' '-Itests/mocks' '-ICore/Inc' '-IApp/Task1' '-IApp/Task2' '-IApp/Task3' 'tests/arm_chassis_teach_smoke.c' 'Core/Src/arm_chassis_sequence.c' '-o' $task3RouteExe
  if ($LASTEXITCODE -ne 0) { throw 'Task 3 route compilation failed' }
  & $task3RouteExe
  if ($LASTEXITCODE -ne 0) { throw 'Task 3 route test failed' }
  foreach ($suite in $suites) {
    $exePath = Join-Path $outputDir ($suite[0] + '.exe')
    $sources = $suite[1..($suite.Length - 1)]
    $mode = @()
    if ($suite[0] -eq 'map_integration') { $mode += @('-DTASK1_ROUTE_YOLO=1','-DTASK2_ROUTE_YOLO=1','-DTASK3_ROUTE_YOLO=1') }
    & $Compiler '-std=c11' '-Wall' '-Wextra' '-Werror' @mode '-I' 'tests/mocks' '-I' 'Core/Inc' @sources '-lm' '-o' $exePath
    if ($LASTEXITCODE -ne 0) { throw "$($suite[0]) compilation failed" }
    & $exePath
    if ($LASTEXITCODE -ne 0) { throw "$($suite[0]) test failed" }
    Write-Output "$($suite[0]): PASS"
  }
  $r41Exe = Join-Path $outputDir 'r41_route.exe'
  & $Compiler '-std=c11' '-Wall' '-Wextra' '-Werror' '-DCHASSIS_ROUTE_R41=1' '-I' 'tests/mocks' '-I' 'Core/Inc' 'tests/r41_route_smoke.c' 'Core/Src/map_path.c' 'Core/Src/chassis_task1.c' '-lm' '-o' $r41Exe
  if ($LASTEXITCODE -ne 0) { throw 'R41 route compilation failed' }
  & $r41Exe
  if ($LASTEXITCODE -ne 0) { throw 'R41 route regression failed' }
  $qrRealExe = Join-Path $outputDir 'qr_wait_real.exe'
  & $Compiler '-std=c11' '-Wall' '-Wextra' '-Werror' '-DQR_WAIT_SIMULATE_SUCCESS=0' '-I' 'tests/mocks' '-I' 'Core/Inc' 'tests/qr_wait_smoke.c' 'Core/Src/qr_wait.c' '-o' $qrRealExe
  if ($LASTEXITCODE -ne 0) { throw 'real QR wait compilation failed' }
  & $qrRealExe
  if ($LASTEXITCODE -ne 0) { throw 'real QR wait test failed' }
  Write-Output 'qr_wait_real: PASS (no fallback after 5 seconds)'
  $noLeftExe = Join-Path $outputDir 'task1_no_left.exe'
  & $Compiler '-std=c11' '-Wall' '-Wextra' '-Werror' '-DTASK1_SKIP_POST_TURN_LEFT=1' '-DCHASSIS_ROUTE_R41=1' '-DTASK1_ROUTE_YOLO=1' '-DTASK2_ROUTE_YOLO=1' '-I' 'tests/mocks' '-I' 'Core/Inc' 'tests/task1_no_left_smoke.c' 'Core/Src/map_path.c' 'Core/Src/chassis_task1.c' '-lm' '-o' $noLeftExe
  if ($LASTEXITCODE -ne 0) { throw 'Task1 no-left route compilation failed' }
  & $noLeftExe
  if ($LASTEXITCODE -ne 0) { throw 'Task1 no-left route regression failed' }
  $configExe = Join-Path $outputDir 'map_config.exe'
  & $Compiler '-std=c11' '-Wall' '-Wextra' '-Werror' '-I' 'Core/Inc' "-DEXPECTED_STEP_COUNT=$ExpectedCommissioningStepCount" 'tests/map_config_smoke.c' '-o' $configExe
  if ($LASTEXITCODE -ne 0) { throw 'default map config compilation failed' }
  & $configExe
  if ($LASTEXITCODE -ne 0) { throw 'default map config test failed' }
  foreach ($count in 0..14) {
    $defines = @("-DEXPECTED_STEP_COUNT=$count", "-DPATH_COMMISSIONING_STEP_COUNT=$count")
    & $Compiler '-std=c11' '-Wall' '-Wextra' '-Werror' '-I' 'Core/Inc' @defines 'tests/map_config_smoke.c' '-o' $configExe
    if ($LASTEXITCODE -ne 0) { throw "map config $count compilation failed" }
    & $configExe
    if ($LASTEXITCODE -ne 0) { throw "map config $count test failed" }
  }
  foreach ($invalid in @(-1, 15)) {
    $diagnostics = & $Compiler '-std=c11' '-I' 'Core/Inc' "-DPATH_COMMISSIONING_STEP_COUNT=$invalid" '-DEXPECTED_STEP_COUNT=0' 'tests/map_config_smoke.c' '-o' $configExe 2>&1
    if (($LASTEXITCODE -eq 0) -or (($diagnostics | Out-String) -notmatch 'PATH_COMMISSIONING_STEP_COUNT must be 0..14')) {
      throw "map config $invalid was not rejected by the range check"
    }
  }
  Write-Output "map_config: PASS (configured default $ExpectedCommissioningStepCount, overrides 0..14, rejected -1/15)"
} finally { Pop-Location }
