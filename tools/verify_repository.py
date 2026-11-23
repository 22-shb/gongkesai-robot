"""Offline repository audit; Python 3.10+, no third-party packages required."""
from pathlib import Path
import ast
import hashlib
import json
import re
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
errors = []
projects = []
for project in sorted(ROOT.rglob('*.uvprojx')):
    tree = ET.parse(project)
    references = []
    for target in tree.findall('.//Target'):
        seen = set()
        for node in target.findall('.//FilePath'):
            normalized = str((project.parent / node.text.replace('\\', '/')).resolve()).casefold()
            if normalized in seen:
                errors.append(f'Duplicate source in {project.relative_to(ROOT)} [{target.findtext("TargetName")}]: {node.text}')
            seen.add(normalized)
    for node in tree.iter():
        if node.tag == 'FilePath' and node.text:
            references.append(node.text)
        elif node.tag == 'IncludePath' and node.text:
            references.extend(node.text.split(';'))
        elif node.tag == 'ScatterFile' and node.text:
            references.append(node.text)
    for ref in sorted(set(references)):
        if '$' in ref:
            errors.append(f'Unresolved tool variable: {project.relative_to(ROOT)}: {ref}')
            continue
        path = (project.parent / ref.replace('\\', '/')).resolve()
        if not path.is_relative_to(ROOT) or not path.exists():
            errors.append(f'Missing/external Keil reference: {project.relative_to(ROOT)}: {ref}')
    projects.append({'path': project.relative_to(ROOT).as_posix(),
                     'targets': [n.text for n in tree.findall('.//TargetName')],
                     'references_checked': len(set(references))})

python_files = 0
for path in ROOT.rglob('*.py'):
    if any(p in {'tmp', '__pycache__', 'output'} for p in path.relative_to(ROOT).parts):
        continue
    try:
        ast.parse(path.read_text(encoding='utf-8-sig'), filename=str(path))
        python_files += 1
    except (SyntaxError, UnicodeError) as exc:
        errors.append(f'Python syntax/encoding: {path.relative_to(ROOT)}: {exc}')

modified = []
manifest = json.loads((ROOT / 'docs/source-manifest.json').read_text(encoding='utf-8'))
for row in manifest:
    path = ROOT / row['path']
    if not path.is_file():
        errors.append(f'Missing imported file: {row["path"]}')
    elif hashlib.sha256(path.read_bytes()).hexdigest() != row['sha256']:
        modified.append(row['path'])

large = []
for path in ROOT.rglob('*'):
    if not path.is_file() or '.git' in path.parts:
        continue
    if path.stat().st_size >= 100 * 1024 * 1024:
        large.append(path.relative_to(ROOT).as_posix())
    if path.suffix.lower() in {'.c','.h','.py','.ps1','.yaml','.yml','.json','.md','.txt'}:
        text = path.read_text(encoding='utf-8-sig', errors='replace')
        # Only recognized high-confidence credential formats; don't print matches.
        if re.search(r'gh[pousr]_[A-Za-z0-9]{30,}|github_pat_[A-Za-z0-9_]{50,}|AKIA[A-Z0-9]{16}|-----BEGIN (?:RSA |EC |OPENSSH )?PRIVATE KEY-----', text):
            errors.append(f'Potential credential in {path.relative_to(ROOT)}')
if large:
    errors.append(f'Files >=100 MiB: {large}')
report = {'keil_projects': projects, 'python_files_parsed': python_files,
          'imported_files': len(manifest), 'modified_imports': modified,
          'oversize_files': large, 'errors': errors}
out = ROOT / 'docs/validation/repository-audit.json'
out.parent.mkdir(parents=True, exist_ok=True)
out.write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
print(json.dumps(report, ensure_ascii=True, indent=2))
sys.exit(bool(errors))
