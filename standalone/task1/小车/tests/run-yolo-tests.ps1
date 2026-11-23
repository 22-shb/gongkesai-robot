param([string]$Python='python', [string]$Compiler='gcc')
$ErrorActionPreference='Stop'
Push-Location (Split-Path $PSScriptRoot -Parent)
try {
  New-Item -ItemType Directory -Force tests/output | Out-Null
  & $Compiler -std=c99 -Wall -Wextra -Werror -pedantic -shared '-Wl,--export-all-symbols' -DTASK1_FIXED_DROP=0 -DTASK1_TAUGHT_PATH_ENABLED=1 -DTASK1_POST_PICK_BIN_VISION=1 -DTASK1_VISIBLE_TARGET_SEARCH=1 -DTASK1_COMPLETE_FLOW=1 -DTASK1_TRACE_RETURN=1 -DTASK1_BIN_CLOSED_LOOP=1 -Itests/stubs -IApp -IApp/route -ICore/Inc tests/sim_scheme_b.c App/task1_direct_sequence.c App/task1_single_ball.c App/task1_pick_place.c App/task1_taught_path.c App/task1_trace.c App/task1_board.c App/vision_protocol.c App/vision_align.c -lm -o tests/output/sim_b.dll
  if($LASTEXITCODE -ne 0){throw 'Controller simulation compile failed'}
  $taskPython=$Python
  & $taskPython -B -X utf8 tests/test_yolo_sweep.py
  if($LASTEXITCODE -ne 0){throw 'YOLO sweep tests failed'}

  & $Compiler -std=c99 -Wall -Wextra -Werror -pedantic -shared '-Wl,--export-all-symbols' -DTASK1_FIXED_DROP=1 -DTASK1_TAUGHT_PATH_ENABLED=1 -DTASK1_POST_PICK_BIN_VISION=1 -DTASK1_VISIBLE_TARGET_SEARCH=1 -DTASK1_COMPLETE_FLOW=1 -DTASK1_TRACE_RETURN=1 -DTASK1_BIN_CLOSED_LOOP=1 -Itests/stubs -IApp -IApp/route -ICore/Inc tests/sim_scheme_b.c App/task1_direct_sequence.c App/task1_single_ball.c App/task1_pick_place.c App/task1_taught_path.c App/task1_trace.c App/task1_board.c App/vision_protocol.c App/vision_align.c -lm -o tests/output/sim_b.dll
  if($LASTEXITCODE -ne 0){throw 'Fixed drop simulation compile failed'}
  & $taskPython -B -X utf8 tests/test_yolo_sweep.py SweepTests.test_fixed_drop_keeps_jaw_closed_until_arm_finishes
  if($LASTEXITCODE -ne 0){throw 'Fixed drop tests failed'}
} finally { Pop-Location }
