param([string]$Compiler='gcc')
$ErrorActionPreference='Stop'
Push-Location (Split-Path $PSScriptRoot -Parent)
try {
  New-Item -ItemType Directory -Force -Path 'tests/output' | Out-Null
  & $Compiler '-std=c99' '-Wall' '-Wextra' '-Werror' '-pedantic' '-IApp' 'tests/test_control.c' 'App/target_control.c' 'App/target_protocol.c' '-o' 'tests/output/test_control.exe'
  if($LASTEXITCODE -ne 0){throw 'Controller compilation failed'}
  & './tests/output/test_control.exe' | Tee-Object 'docs/controller-tests.log'
  if($LASTEXITCODE -ne 0){throw 'Controller tests failed'}
  & $Compiler '-std=c99' '-Wall' '-Wextra' '-Werror' '-Itests/driver_mocks' '-ICore/Inc' '-IApp' 'tests/test_prepare.c' 'Core/Src/arm_action1.c' 'Core/Src/zdt_x42s.c' '-o' 'tests/output/test_prepare.exe'
  if($LASTEXITCODE -ne 0){throw 'Preparation compilation failed'}
  & './tests/output/test_prepare.exe' | Tee-Object 'docs/preparation-tests.log'
  if($LASTEXITCODE -ne 0){throw 'Preparation tests failed'}
  & $Compiler '-std=c99' '-Wall' '-Wextra' '-Werror' '-Itests/servo_mocks' '-ICore/Inc' 'tests/test_servo_zero.c' 'Core/Src/servo_pwm.c' '-o' 'tests/output/test_servo_zero.exe'
  if($LASTEXITCODE -ne 0){throw 'Servo compilation failed'}
  & './tests/output/test_servo_zero.exe' | Tee-Object 'docs/servo-tests.log'
  if($LASTEXITCODE -ne 0){throw 'Servo tests failed'}
  & $Compiler '-std=c99' '-Wall' '-Wextra' '-Werror' '-Itests/board_mocks' '-Itests/driver_mocks' '-ICore/Inc' '-IApp' 'tests/test_board.c' 'App/target_control.c' 'App/target_protocol.c' '-o' 'tests/output/test_board.exe'
  if($LASTEXITCODE -ne 0){throw 'Board compilation failed'}
  & './tests/output/test_board.exe' | Tee-Object 'docs/board-tests.log'
  if($LASTEXITCODE -ne 0){throw 'Board tests failed'}
  & $Compiler '-std=c99' '-Wall' '-Wextra' '-Werror' '-DTARGET_CAMERA_LINK_TEST=1' '-Itests/board_mocks' '-Itests/driver_mocks' '-ICore/Inc' '-IApp' 'tests/test_ok_link.c' 'App/target_control.c' 'App/target_protocol.c' '-o' 'tests/output/test_ok_link.exe'
  if($LASTEXITCODE -ne 0){throw 'OK link compilation failed'}
  & './tests/output/test_ok_link.exe' | Tee-Object 'docs/ok-link-tests.log'
  if($LASTEXITCODE -ne 0){throw 'OK link tests failed'}
} finally {Pop-Location}
