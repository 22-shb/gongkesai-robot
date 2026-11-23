"""Build one complete MaixVision source project, excluding field-generated settings."""
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED
from build_standalone import build as build_standalone

ROOT = Path(__file__).resolve().parent
OUTPUT = ROOT / '任务二大靶_视觉_MaixVision.zip'


def build(output=OUTPUT):
    build_standalone()
    files = [line[4:].strip() for line in (ROOT/'app.yaml').read_text(encoding='utf-8').splitlines()
             if line.startswith('  - ')]
    if 'main.py' not in files or 'calibration.json' in files:
        raise ValueError('Invalid project manifest')
    for name in files:
        path = (ROOT/name).resolve()
        if path.parent != ROOT or not path.is_file():
            raise ValueError('Invalid project file: ' + name)
    with ZipFile(output, 'w', ZIP_DEFLATED) as archive:
        for name in files:
            archive.write(ROOT/name, name)
        for name in ('main.py', 'calibrate.py'):
            archive.write(ROOT/'单文件版'/name, '单文件版/'+name)
    return Path(output)


if __name__ == '__main__':
    print(build())
