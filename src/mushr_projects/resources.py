"""Resources shipped alongside the standalone Python package."""
from hashlib import sha256
from pathlib import Path

ROOT = Path(__file__).resolve().parent
VENDOR = ROOT / "_vendor"
MODEL = VENDOR / "mushr/mush_nano.xml"
UPSTREAM_SHA = "4cd28c49f97eb0aaba5224dd353c0c8c1b711275"


def verify_vendor():
    for line in (VENDOR / "SHA256SUMS").read_text(encoding="ascii").splitlines():
        expected, relative = line.split("  ", 1)
        if sha256((VENDOR / relative).read_bytes()).hexdigest() != expected:
            raise ValueError(f"Bundled upstream file differs from its manifest: {relative}")


def writable_output(path):
    """Normalize output paths supplied by the caller."""
    return Path(path).resolve()
