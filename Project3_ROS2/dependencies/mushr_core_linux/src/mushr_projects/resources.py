"""Locate workspace configuration and verify the vendored external source tree."""
from hashlib import sha256
import os
from pathlib import Path

def workspace():
    override = os.environ.get("MUSHR_WORKSPACE")
    candidates = ([Path(override)] if override else
                  [*Path(__file__).resolve().parents, Path.cwd(), *Path.cwd().parents])
    for path in candidates:
        if (path / "configs/project2/navigation.json").is_file() and (path / "third_party/mpc_python/mpc_python/cvxpy_mpc/cvxpy_mpc.py").is_file():
            return path.resolve()
    raise FileNotFoundError("Set MUSHR_WORKSPACE to the directory containing configs and third_party/mpc_python")

ROOT = workspace()
CHECKOUT = ROOT / "third_party/mpc_python"
UPSTREAM = CHECKOUT / "mpc_python"
UPSTREAM_SHA = "4cd28c49f97eb0aaba5224dd353c0c8c1b711275"


def verify_vendor():
    manifest = CHECKOUT.with_suffix(".sha256")
    for line in manifest.read_text(encoding="utf-8").splitlines():
        expected, relative = line.split("  ", 1)
        if sha256((ROOT / relative).read_bytes()).hexdigest() != expected:
            raise ValueError(f"Vendored file differs from the migration snapshot: {relative}")


def writable_output(path):
    """Normalize output paths supplied by the caller."""
    return Path(path).resolve()

