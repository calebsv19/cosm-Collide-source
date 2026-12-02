# Collision quick start

Run these examples from the public Collide source directory. The first reads a
bundled STL with Python 3. The second uses the executable from the
[Apple Silicon build instructions](../README.md#build-on-apple-silicon-macos)
to save a collision run and inspect its final state.

## Inspect the calibration box

The C0 fixture is an ASCII STL. Check its bytes against the published
[calibration manifest](../assets/collision3d/compound_calibration_stl/manifest.json)
and count the triangles in the mesh.

```sh
python3 - <<'PY'
import hashlib
import json
from pathlib import Path

root = Path("assets/collision3d/compound_calibration_stl")
assets = json.loads((root / "manifest.json").read_text())["assets"]
box = next(asset for asset in assets if asset["id"] == "c0_box_v1")
mesh = (root / box["source_path"]).read_bytes()
if hashlib.sha256(mesh).hexdigest() != box["sha256"]:
    raise SystemExit("C0 box checksum mismatch")
triangles = sum(line.strip().startswith(b"facet normal ") for line in mesh.splitlines())
print(f'{box["id"]}: {triangles} triangles, {len(mesh)} bytes')
PY
```

Expect `c0_box_v1: 12 triangles, 1633 bytes`. The
[generation summary](../assets/collision3d/compound_calibration_stl/curated/c0_box_v1/generation_summary.json)
records the box dimensions in source units. Fresh collider preparation uses
additional tools from the development workspace.

## Save and inspect a run

Impact Gauntlet is a separate, built-in five-ball scenario. Run it headlessly
and save the final state and preview in a fresh directory. Use the same shell
for both commands.

```sh
result=$(mktemp -d)
./build/working/clang/ball_bounce_sim --headless-run=impact-gauntlet --output-dir="$result"
```

Read the saved JSON with Python. You can repeat this step after the simulation
has exited.

```sh
python3 - "$result/summary.json" <<'PY'
import json
from pathlib import Path
import sys

path = Path(sys.argv[1])
state = json.loads(path.read_text())
print(f'{state["scenario"]}: {state["ticks"]} ticks at {state["fixed_tick_hz"]} Hz')
print(f'{state["ball_count"]} balls, total kinetic energy {state["total_kinetic_energy_j"]:.6f} J')
print("Preview:", path.parent / state["artifacts"]["preview_bmp"])
PY
```

The run ends at tick 600 (10 seconds at 60 Hz) with five balls and total kinetic
energy of about 2.387705 J. The `balls` array holds each ball's final position
in metres and velocity in metres per second. Open the printed `preview.bmp`
path to view the final frame.
