$ErrorActionPreference = 'Stop'
$root = Split-Path $PSScriptRoot -Parent
Push-Location $root
try {
  $outputDir = Join-Path $root 'tmp/uart5-task8-test-20261030'
  New-Item -ItemType Directory -Force -Path $outputDir | Out-Null
  & gcc '-std=c11' '-Wall' '-Wextra' '-Werror' '-I' 'tests/uart5_task8_mocks' '-I' 'tests/mocks' '-I' 'Core/Inc' '-I' 'tests/firmware' 'tests/uart5_task8_test_smoke.c' 'tests/firmware/uart5_task8_test.c' 'Core/Src/map_path.c' 'Core/Src/chassis_task1.c' '-lm' '-o' (Join-Path $outputDir 'uart5_task8_test.exe')
  if ($LASTEXITCODE -ne 0) { throw 'Independent UART5 test compilation failed' }
  & (Join-Path $outputDir 'uart5_task8_test.exe')
  if ($LASTEXITCODE -ne 0) { throw 'Independent UART5 test regression failed' }
  & gcc '-std=c11' '-Wall' '-Wextra' '-Werror' '-I' 'tests/mocks' '-I' 'Core/Inc' 'tests/uart5_task8_arm_pose_smoke.c' 'Core/Src/arm_action1.c' 'Core/Src/zdt_x42s.c' '-o' (Join-Path $outputDir 'uart5_task8_arm_pose.exe')
  if ($LASTEXITCODE -ne 0) { throw 'Grab pose UART4 compilation failed' }
  & (Join-Path $outputDir 'uart5_task8_arm_pose.exe')
  if ($LASTEXITCODE -ne 0) { throw 'Grab pose UART4 regression failed' }
  $armCompiler = 'D:/Keil_v5/ARM/ARMCC/Bin/armcc.exe'
  if (Test-Path -LiteralPath $armCompiler) {
    & $armCompiler '--cpu=Cortex-M4.fp' '--c99' '-DSTM32F407xx' '-DUSE_HAL_DRIVER' '-I' 'Core/Inc' '-I' 'Drivers/STM32F4xx_HAL_Driver/Inc' '-I' 'Drivers/STM32F4xx_HAL_Driver/Inc/Legacy' '-I' 'Drivers/CMSIS/Device/ST/STM32F4xx/Include' '-I' 'Drivers/CMSIS/Include' '-c' 'tests/firmware/uart5_task8_test.c' '-o' (Join-Path $outputDir 'uart5_task8_test.o')
    if ($LASTEXITCODE -ne 0) { throw 'STM32 ARM object compilation failed' }
    Write-Output 'STM32F407 ARM compile: PASS (isolated object only)'
  }
} finally { Pop-Location }
