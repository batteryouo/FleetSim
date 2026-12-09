"""Installs a built fleetsim wheel into a fresh virtual environment and runs one World episode from it.

Usage: python tests/check_wheel.py WHEEL. Needs GODOT_BIN. The venv uses --system-site-packages so numpy
comes from the host. The episode runs outside the checkout with PYTHONPATH and FLEETSIM_LIBRARY removed, so
both the package and the library must come from the wheel.
"""
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import venv

ROOT = Path(__file__).resolve().parents[1]
EPISODE = r"""
import sys
from pathlib import Path
import fleetsim
from fleetsim import _library
prefix = Path(sys.prefix).resolve()
package, library = Path(fleetsim.__file__).resolve(), _library.PATH
print("package", package)
print("library", library)
assert prefix in package.parents and prefix in library.parents, "fleetsim did not load from the venv"
config = fleetsim.Config.from_files(sys.argv[1], sys.argv[2], None, ["r"])
with fleetsim.World.launch() as world:
  world.configure(config)
  observation = world.reset(7, [(0, 0, 0)])
  for _ in range(10):
    observation = world.step([(0.3, 0.1)])
print("episode", observation.step, observation.robots[0].pose)
assert observation.step == 10
"""

def main(argv: list) -> int:
  if len(argv) != 2:
    print("Usage: check_wheel.py WHEEL", file=sys.stderr)
    return 2
  wheel = Path(argv[1]).resolve()
  if not os.environ.get("GODOT_BIN"):
    print("Set GODOT_BIN to the Godot console executable", file=sys.stderr)
    return 2
  target = ROOT / "build" / "wheel-check"
  if target.exists():
    shutil.rmtree(target)
  venv.EnvBuilder(system_site_packages=True, with_pip=True).create(target)
  python = target / ("Scripts/python.exe" if os.name == "nt" else "bin/python")
  subprocess.run([str(python), "-m", "pip", "install", "--no-deps", "--quiet", str(wheel)], check=True)
  environment = {key: value for key, value in os.environ.items() if key not in ("PYTHONPATH", "FLEETSIM_LIBRARY")}
  environment["FLEETSIM_SIM_DIR"] = str(ROOT / "sim")
  with tempfile.TemporaryDirectory(prefix="fleetsim-wheel-") as folder:
    script = Path(folder) / "episode.py"
    script.write_text(EPISODE, encoding="utf-8")
    generated = ROOT / "sim" / "generated"
    process = subprocess.run([str(python), str(script), str(generated / "test_room.json"),
                              str(generated / "robots" / "a100.json")], cwd=folder, env=environment)
  return process.returncode

if __name__ == "__main__":
  sys.exit(main(sys.argv))
