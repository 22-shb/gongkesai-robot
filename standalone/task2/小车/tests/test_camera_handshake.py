"""Feed actual C HAL TX capture into the real camera command parser/session."""
import ast
import importlib.util
from pathlib import Path
import sys
import types

root = Path(__file__).resolve().parents[1]
vision = Path(sys.argv[1]) if len(sys.argv)>1 else root.parent / "视觉"
if not (vision / "protocol.py").exists():
    vision = Path("D:/HAL_project/任务二大靶/视觉")
# The camera protocol imports only two detector constants; load their actual
# literals without importing hardware/vision packages into this UART-only test.
detector = types.ModuleType("detector")
for node in ast.parse((vision / "detector.py").read_text(encoding="utf-8-sig")).body:
    if isinstance(node, ast.Assign):
        for name in node.targets:
            if isinstance(name, ast.Name) and name.id in ("COLOR_NAME", "MODE_TARGET"):
                setattr(detector, name.id, ast.literal_eval(node.value))
sys.modules["detector"] = detector
spec = importlib.util.spec_from_file_location("camera_protocol_actual", vision / "protocol.py")
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
wire = (root / "docs/ok-handshake.bin").read_bytes()
assert wire == bytes.fromhex("A5 03 03 5A 4F 4B")
for split in range(len(wire) + 1):
    parser = module.CmdParser()
    session = module.TargetSession()
    assert session.state == "WAIT_OK"
    for chunk in (wire[:split], wire[split:]):
        for cmd, param in parser.feed(chunk):
            session.handle(cmd, param)
    assert session.state == "TRACK" and session.color == 3
    for cmd, param in parser.feed(wire):
        session.handle(cmd, param)
    assert session.state == "TRACK"
    reply = session.observe(None)
    assert reply[:4] == bytes.fromhex("A3 B3 03 03") and reply[4] == 0
print("PASS actual C -> actual camera parser: WAIT_OK to TRACK; all7 split points; repeated OK idempotent; MODE3 report")
run_wire = (root / "docs/camera-run-command-stream.bin").read_bytes()
parser = module.CmdParser()
session = module.TargetSession()
selected = []
offset = 0
running = False
stopped = False
while offset < len(run_wire):
    assert run_wire[offset:offset+1] == b"\xa5"
    length = 4 if run_wire[offset+1] == 0 else 6
    chunk = run_wire[offset:offset+length]
    assert not stopped, "no further camera commands after completed target"
    for cmd, param in parser.feed(chunk):
        session.handle(cmd, param)
    if length == 6:
        assert session.state == "TRACK"
        selected.append(session.color)
        running = True
        assert session.observe(None)[3] == session.color
    elif running:
        stopped = True
        assert session.observe(None) is None, "camera must stop returning MODE3 after DONE STOP"
    offset += length
assert selected == [3] and stopped
print("PASS single-blue actual C -> R4 camera: select3+OK, final STOP disables MODE3, no red/green commands or restart")
