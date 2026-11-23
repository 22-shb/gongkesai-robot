param([string]$ProjectPath=(Join-Path (Split-Path $PSScriptRoot -Parent) 'MDK-ARM/Task three.uvprojx'))
$ErrorActionPreference='Stop'
$resolvedProject=[IO.Path]::GetFullPath($ProjectPath)
$project=[Xml.XmlDocument]::new()
$project.Load($resolvedProject)
$targets=@($project.Project.Targets.Target)
if($targets.Count -ne 1 -or $targets[0].TargetName -ne 'Task three'){throw 'Expected the standalone Task three target'}
foreach($target in $targets){
  if([string]::IsNullOrWhiteSpace([string]$target.pArmCC) -or $target.uAC6 -ne '0'){
    throw 'Missing native ARMCC5 selection pArmCC: Keil 5.41 cannot reliably read this project'
  }
  $cpu=[string]$target.TargetOption.TargetCommonOption.Cpu
  if($cpu -notmatch 'IRAM\(0x[0-9A-Fa-f]+,0x[0-9A-Fa-f]+\)' -or $cpu -notmatch 'IROM\(0x[0-9A-Fa-f]+,0x[0-9A-Fa-f]+\)'){
    throw 'CPU memory descriptors must contain start,size pairs, not address ranges'
  }
  $asmInclude=[string]$target.SelectSingleNode('TargetOption/TargetArmAds/Aads/VariousControls/IncludePath').InnerText
  if($asmInclude.Length -gt 0 -and [string]::IsNullOrWhiteSpace($asmInclude)){throw 'Whitespace-only assembler include path'}
  $link=$target.TargetOption.TargetArmAds.LDads
  if($link.umfTarg -ne '0' -or $link.ScatterFile -ne '.\task3.sct'){throw 'Expected explicit task3.sct linker layout'}
}
if($project.SelectNodes('//RTE/components/component').Count){throw 'Local CMSIS/HAL project must not contain incomplete RTE component references'}
$projectDir=Split-Path $resolvedProject -Parent
$root=Split-Path $projectDir -Parent
$sources=@($project.SelectNodes('//Groups/Group/Files/File'))
if($sources.Count -ne 39){throw 'Unexpected source list change'}
$sourceNames=@($sources | ForEach-Object {[string]$_.FileName})
foreach($required in @('tim.c','servo_pwm.c')){if(@($sourceNames | Where-Object {$_ -eq $required}).Count -ne 1){throw "Missing/duplicate servo startup source: $required"}}
foreach($source in $sources){
  $full=[IO.Path]::GetFullPath((Join-Path $projectDir $source.FilePath))
  if(-not $full.StartsWith($root+[IO.Path]::DirectorySeparatorChar,[StringComparison]::OrdinalIgnoreCase) -or -not(Test-Path -LiteralPath $full)){
    throw "Missing/external project source: $full"
  }
}
Write-Output 'PASS: Keil native compiler metadata, CPU memory layout, clean assembler arguments, explicit scatter, 39 local sources'
