param([string]$KeilRoot = 'D:/Keil_v5',[switch]$CameraLinkTest,[switch]$LaserCalibration)
$ErrorActionPreference = 'Stop'
if ($CameraLinkTest -and $LaserCalibration) { throw 'Select one diagnostic build' }
Push-Location $PSScriptRoot
try {
  $compilerDir = Join-Path $KeilRoot 'ARM/ARMCC/bin'
  $projectName=if($CameraLinkTest){'uart5_ok_test.uvprojx'}else{'任务二大靶_M1M2_V2.uvprojx'}
  $outputName=if($CameraLinkTest){'task2_uart5_ok_test'}else{'task2_m1_m2_v2'}
  $outputDir=if($CameraLinkTest){'MDK-ARM/uart5_ok_test'}else{'MDK-ARM/build'}
  $logName=if($CameraLinkTest){'uart5-ok-test-build'}else{'build'}
  if ($LaserCalibration) {
    $outputName='task2_laser_calibration'
    $outputDir='MDK-ARM/laser_calibration'
    $logName='laser-calibration-build'
  }
  New-Item -ItemType Directory -Force -Path $outputDir | Out-Null
  [xml]$projectXml = Get-Content (Join-Path 'MDK-ARM' $projectName) -Raw
  $controls = $projectXml.Project.Targets.Target.TargetOption.TargetArmAds.Cads.VariousControls
  $compileArgs = @('--cpu=Cortex-M4.fp.sp','--c99','-O2','-g','--apcs=interwork','--split_sections','--diag_error=warning')
  if ($LaserCalibration) { $compileArgs += '-DTARGET_LASER_CALIBRATION=1' }
  foreach ($define in $controls.Define.Split(',')) { $compileArgs += "-D$define" }
  foreach ($include in $controls.IncludePath.Split(';')) {
    $compileArgs += @('-I', [IO.Path]::GetFullPath((Join-Path "$PSScriptRoot/MDK-ARM" $include)))
  }
  $objects = @()
  foreach ($file in $projectXml.SelectNodes('//Groups/Group/Files/File')) {
    $sourcePath = [IO.Path]::GetFullPath((Join-Path "$PSScriptRoot/MDK-ARM" $file.FilePath))
    if (-not $sourcePath.StartsWith($PSScriptRoot + [IO.Path]::DirectorySeparatorChar, [StringComparison]::OrdinalIgnoreCase)) {
      throw "Source outside standalone project: $sourcePath"
    }
    $objectPath = Join-Path $outputDir ([IO.Path]::GetFileNameWithoutExtension($sourcePath) + '.o')
    if ($file.FileType -eq '2') {
      & (Join-Path $compilerDir 'armasm.exe') '--cpu=Cortex-M4.fp.sp' '-g' '--apcs=interwork' $sourcePath '-o' $objectPath
    } else {
      & (Join-Path $compilerDir 'armcc.exe') @compileArgs '-c' $sourcePath '-o' $objectPath
    }
    if ($LASTEXITCODE -ne 0) { throw "Compilation failed: $sourcePath" }
    $objects += $objectPath
  }
  $linkOutput = & (Join-Path $compilerDir 'armlink.exe') '--cpu=Cortex-M4.fp.sp' @objects '--strict' '--scatter' 'MDK-ARM/task2.sct' '--summary_stderr' '--info=summarysizes,sizes,totals,unused,veneers' '--map' '--xref' '--callgraph' '--symbols' '--list' "$outputDir/$outputName.map" '-o' "$outputDir/$outputName.axf" 2>&1
  $linkExit=$LASTEXITCODE
  $linkOutput | Tee-Object -FilePath "docs/$logName.log"
  if ($linkExit -ne 0) { throw 'Firmware link failed' }
  & (Join-Path $compilerDir 'fromelf.exe') '--i32combined' '--output' "$outputDir/$outputName.hex" "$outputDir/$outputName.axf"
  if ($LASTEXITCODE -ne 0) { throw 'HEX conversion failed' }
  Get-FileHash "$outputDir/$outputName.hex" -Algorithm SHA256 | Format-List | Out-File "docs/$outputName-sha256.txt"
  Write-Output 'Full STM32F407 ARMCC firmware: PASS'
} finally { Pop-Location }


