param([string]$Compiler='gcc')
$ErrorActionPreference='Stop'
& (Join-Path $PSScriptRoot 'verify-keil-project.ps1')
Push-Location (Split-Path $PSScriptRoot -Parent)
try {
  New-Item -ItemType Directory -Force -Path 'tests/output' | Out-Null
  foreach ($distance in 0,1000) {
    & $Compiler "-DTASK3_SCAN_MAX_MM=$distance" '-std=c99' '-Wall' '-Wextra' '-Werror' '-pedantic' '-IApp' 'tests/test_task3.c' 'App/task3_control.c' 'App/task3_protocol.c' '-o' 'tests/output/test_task3.exe'
    if($LASTEXITCODE -ne 0){throw 'Controller compilation failed'}
    & './tests/output/test_task3.exe'
    if($LASTEXITCODE -ne 0){throw 'Controller tests failed'}
  }
  & $Compiler '-DTASK3_SCAN_MAX_MM=1000' '-std=c99' '-Wall' '-Wextra' '-Werror' '-Itests/board_mocks' '-Itests/driver_mocks' '-ICore/Inc' '-IApp' 'tests/test_board.c' 'App/task3_control.c' 'App/task3_protocol.c' '-o' 'tests/output/test_board.exe'
  if($LASTEXITCODE -ne 0){throw 'Board compilation failed'}
  & './tests/output/test_board.exe' | Tee-Object 'docs/board-tests.log'
  if($LASTEXITCODE -ne 0){throw 'Board tests failed'}
  & $Compiler '-std=c99' '-Wall' '-Wextra' '-Werror' '-Itests/driver_mocks' '-ICore/Inc' '-IApp' 'tests/test_prepare.c' 'Core/Src/arm_action1.c' 'Core/Src/zdt_x42s.c' '-o' 'tests/output/test_prepare.exe'
  if($LASTEXITCODE -ne 0){throw 'Preparation compilation failed'}
  & './tests/output/test_prepare.exe' | Tee-Object 'docs/preparation-tests.log'
  if($LASTEXITCODE -ne 0){throw 'Preparation tests failed'}
  & $Compiler '-std=c99' '-Wall' '-Wextra' '-Werror' '-Itests/servo_mocks' '-ICore/Inc' 'tests/test_servo_startup.c' 'Core/Src/servo_pwm.c' '-o' 'tests/output/test_servo_startup.exe'
  if($LASTEXITCODE -ne 0){throw 'Servo startup compilation failed'}
  & './tests/output/test_servo_startup.exe' | Tee-Object 'docs/servo-startup-tests.log'
  if($LASTEXITCODE -ne 0){throw 'Servo startup tests failed'}
  & $Compiler '-std=c11' '-Wall' '-Wextra' '-Werror' '-pedantic' '-IApp' 'tests/test_record.c' 'App/arm_record.c' 'App/record_protocol.c' '-o' 'tests/output/test_record.exe'
  if($LASTEXITCODE -ne 0){throw 'Record module compilation failed'}
  & './tests/output/test_record.exe' 'tests/output/record-wire.bin'
  if($LASTEXITCODE -ne 0){throw 'Record module tests failed'}
  & $Compiler '-std=c99' '-Wall' '-Wextra' '-Werror' '-Itests/driver_mocks' '-ICore/Inc' 'tests/test_release.c' 'Core/Src/arm_motor_release.c' '-o' 'tests/output/test_release.exe'
  if($LASTEXITCODE -ne 0){throw 'Release driver compilation failed'}
  & './tests/output/test_release.exe' | Tee-Object 'docs/release-tests.log'
  if($LASTEXITCODE -ne 0){throw 'Release driver tests failed'}
} finally {Pop-Location}
