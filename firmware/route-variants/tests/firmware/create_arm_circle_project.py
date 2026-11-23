"""Generate the isolated demo project/executor; never edits production inputs."""
from pathlib import Path
import copy
import hashlib
import io
import json
import sys
import xml.etree.ElementTree as ET

project = Path(__file__).resolve().parents[2]
outputs = {}
def publish(path, content):
    outputs[str(path)] = content

def publish_xml(path, tree):
    stream = io.BytesIO()
    tree.write(stream, encoding='utf-8', xml_declaration=True)
    publish(path, stream.getvalue().decode('utf-8'))
source = project / 'Core/Src/arm_action1.c'
text = source.read_text(encoding='utf-8')
text = text.replace('#include "arm_action1.h"', '#include "arm_circle_demo.h"')
text = text.replace('ARM_ACTION1_BASE_RPM, ARM_ACTION1_ELBOW_RPM, ARM_ACTION1_SHOULDER_RPM',
                    '6U, 6U, 6U')
text = text.replace('ARM_ACTION1_TIMEOUT_MS', '45000U')
text = text.replace('ARM_ACTION1_ENDPOINT_TOL_UNITS', '54LL')
text = text.replace('void ArmAction1_Stop(void)\n{',
                    'void ArmAction1_Stop(void)\n{\n  ArmCircleMotion_StreamCancel();')
# Compute the longest motor travel, then scale per-axis nominal RPM. The Emm
# drivers trigger together; finite RPM/acceleration means this is approximate.
text = text.replace('  int64_t delta, pulses;\n  HAL_StatusTypeDef result;',
                    '  int64_t delta, pulses, longest = 0LL;\n'
                    '  uint16_t rpm;\n  HAL_StatusTypeDef result;')
anchor = '  memcpy(action.start, action.current, sizeof(action.start));\n'
text = text.replace(anchor, anchor + '''  for (i = 0U; i < ARM_MOTOR_COUNT; i++)
  {
    delta = Abs64(action.target[i] - action.current[i]);
    if (delta > longest) longest = delta;
  }
''')
text = text.replace('    result = ZDT_MovePositionEmm(ZDT_BUS_ARM, (uint8_t)(i + 1U),\n'
                    '        pulses < 0 ? ZDT_DIR_CCW : ZDT_DIR_CW, action_rpm[i], ARM_ACTION1_ACCEL_GRADE,',
                    '''    rpm = longest == 0LL ? 1U : (uint16_t)
        ((Abs64(delta) * action_rpm[i] + longest / 2LL) / longest);
    if (rpm == 0U) rpm = 1U;
    result = ZDT_MovePositionEmm(ZDT_BUS_ARM, (uint8_t)(i + 1U),
        pulses < 0 ? ZDT_DIR_CCW : ZDT_DIR_CW, rpm, ARM_ACTION1_ACCEL_GRADE,''')
text += '''
/* Consecutive waypoint API, isolated from the competition executor. Targets
 * always use the original ConfirmZero baseline, never the previous endpoint. */
bool ArmCircleMotion_Move(const int32_t offsets[3])
{
  uint8_t i;
  if (offsets == NULL || !CanStart() || !CheckHold()) return false;
  for (i = 0U; i < 3U; i++)
    if (offsets[i] < -90000 || offsets[i] > 90000) return false;
  memcpy(action_cdeg, offsets, sizeof(action_cdeg));
  SelectTarget(true);
  MoveAll();
  return action.state == ARM_ACTION_MOVING || action.state == ARM_ACTION_DONE;
}
'''
text += '\n#include "arm_circle_stream.inc"\n'
text = ('/* Generated isolated derivative of Core/Src/arm_action1.c.\n'
        f' * Source SHA256: {hashlib.sha256(source.read_bytes()).hexdigest()}\n'
        ' * Regenerate with tests/firmware/create_arm_circle_project.py. */\n' + text)
publish(project / 'tests/firmware/arm_circle_motion.c', text)

tree = ET.parse(project / 'MDK-ARM/gongkesai.uvprojx')
targets = tree.getroot().find('Targets')
target = copy.deepcopy(next(t for t in targets if t.findtext('TargetName') == 'arm_ik_probe'))
for node in list(targets):
    targets.remove(node)
targets.append(target)
target.find('TargetName').text = 'arm_circle_demo'
common = target.find('TargetOption/TargetCommonOption')
common.find('OutputDirectory').text = 'arm_circle_demo\\'
common.find('OutputName').text = 'arm_circle_demo'
for stage in ('BeforeCompile', 'BeforeMake', 'AfterMake'):
    for node in common.findall(f'{stage}/*'):
        if node.tag.startswith('RunUserProg'):
            node.text = '0'
controls = target.find('TargetOption/TargetArmAds/Cads/VariousControls')
controls.find('Define').text = ('USE_HAL_DRIVER,STM32F407xx,ARM_READ_ONLY_MODE=1,'
    'ARM_SINGLE_MOTOR_TEST_MODE=0,ARM_MANUAL_RELEASE_ON_BOOT=1,ARM_ACTION1_MODE=0,'
    'ARM_IK_TEST_MODE=0,ARM_CIRCLE_STANDALONE=1')
controls.find('IncludePath').text += ';../tests/firmware'
files = None
for node in target.findall('Groups/Group/Files/File'):
    if node.findtext('FileName') == 'main.c':
        node.find('FileName').text = 'arm_circle_main.c'
        node.find('FilePath').text = '../tests/firmware/arm_circle_main.c'
    if node.findtext('FileName') == 'arm_action1.c':
        node.find('FileName').text = 'arm_circle_motion.c'
        node.find('FilePath').text = '../tests/firmware/arm_circle_motion.c'
for group in target.findall('Groups/Group'):
    if any(n.findtext('FileName') == 'arm_circle_main.c' for n in group.findall('Files/File')):
        files = group.find('Files')
assert files is not None
for name, path in [('arm_circle_demo.c', '../tests/firmware/arm_circle_demo.c'),
                   ('arm_circle_path.c', '../../arm_ik_3axis/arm_circle_path.c')]:
    entry = ET.SubElement(files, 'File')
    ET.SubElement(entry, 'FileName').text = name
    ET.SubElement(entry, 'FileType').text = '1'
    ET.SubElement(entry, 'FilePath').text = path
ET.indent(tree, space='  ')
publish_xml(project / 'MDK-ARM/gongkesai_arm_circle.uvprojx', tree)

options = project / 'MDK-ARM/gongkesai.uvoptx'
if options.exists():
    option_tree = ET.parse(options)
    root = option_tree.getroot()
    old = next((n for n in root.findall('Target')
                if n.findtext('TargetName') == 'arm_ik_probe'), None)
    if old is not None:
        selected = copy.deepcopy(old)
        for node in root.findall('Target'):
            root.remove(node)
        selected.find('TargetName').text = 'arm_circle_demo'
        root.append(selected)
        ET.indent(option_tree, space='  ')
        publish_xml(project / 'MDK-ARM/gongkesai_arm_circle.uvoptx', option_tree)
if '--emit-json' in sys.argv:
    print(json.dumps(outputs))
else:
    for path, content in outputs.items():
        Path(path).write_text(content, encoding='utf-8')
    print('Created isolated arm_circle_demo target and motion executor.')
