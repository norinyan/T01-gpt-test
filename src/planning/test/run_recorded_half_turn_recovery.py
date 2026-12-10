#!/usr/bin/env python3
"""Compile and run only the frozen recorded-world half-turn recovery scenario."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shlex
import shutil
import subprocess

p = argparse.ArgumentParser(description=__doc__)
p.add_argument("run", type=Path)
p.add_argument("--domain", type=int, default=168)
p.add_argument("--maps", type=Path, required=True)
p.add_argument("--output", type=Path)
a = p.parse_args()
run = a.run.resolve()
candidate = run / "planning"
output = (a.output or run / "results_half_turn").resolve()
output.mkdir(exist_ok=False)
config = output / "config"
shutil.copytree(candidate / "deployment/bringup/config/planning", config)
maps = a.maps.resolve()
fixture = Path(__file__).resolve().parent / "fixtures/recorded/t01_half_turn_20261125.json"
node = candidate / "local_planning/t01/src/local_node.cpp"
source = Path(__file__).resolve().with_name("recorded_half_turn_recovery.cpp")
build = run / "build/local_planning"
target = build / "CMakeFiles/_local_pa002_node.dir"
flags = {}
for line in (target / "flags.make").read_text().splitlines():
    if line.startswith("CXX_") and " = " in line:
        key, value = line.split(" = ", 1)
        flags[key] = shlex.split(value)
link = shlex.split((target / "link.txt").read_text())
command = link[:1] + flags["CXX_DEFINES"] + flags["CXX_INCLUDES"] + flags["CXX_FLAGS"] + link[1:]
command.insert(1, "-DLOCAL_NODE_SOURCE=" + json.dumps(str(node)))
objects = [i for i, v in enumerate(command) if v.endswith(".cpp.o")]
assert len(objects) == 1
command[objects[0]] = str(source)
binary = output / "recorded_half_turn_recovery"
command[command.index("-o") + 1] = str(binary)
sha = lambda path: hashlib.sha256(path.read_bytes()).hexdigest()
manifest = {
    "scope": "One derived closed loop: real recorded world goal and near-180deg start, current frozen PNC map, one declared8cm post-turn plant slip. Not raw bag playback.",
    "candidate": str(candidate),
    "fixture": json.loads(fixture.read_text()),
    "source_sha256": {str(path.relative_to(candidate)): sha(path) for path in (
        node, node.with_name("scan.cpp"), candidate / "local_planning/t01/include/local_planning/scan.h",
        candidate / "global_planning/t01/src/robot.cpp", candidate / "global_planning/t01/include/global_planning/navigation.h")},
    "test_source_sha256": sha(source),
    "map_sha256": {name: sha(maps / name) for name in ("ground.pcd", "obstacles.pcd", "map.yaml", "map.bin")},
    "config_sha256": {name: sha(config / name) for name in ("local.yaml", "global.yaml", "robot.yaml")},
    "compile_command": command,
    "domain": a.domain,
}
(output / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n")
with (output / "compile.log").open("w") as f:
    compiled = subprocess.run(command, cwd=build, stdout=f, stderr=subprocess.STDOUT)
if compiled.returncode:
    print((output / "compile.log").read_text()[-6000:])
    raise SystemExit(compiled.returncode)
cmd = [str(binary), str(config), str(maps), str(fixture), str(output)]
env = dict(os.environ, ROS_DOMAIN_ID=str(a.domain), ROS_LOCALHOST_ONLY="1")
with (output / "run.log").open("w") as f:
    result = subprocess.run(cmd, cwd=build, env=env, stdout=f, stderr=subprocess.STDOUT, timeout=180)
(output / "exit.json").write_text(json.dumps({"returncode": result.returncode, "command": cmd}, indent=2) + "\n")
print((output / "run.log").read_text()[-6000:])
raise SystemExit(result.returncode)
