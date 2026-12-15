"""Console wrapper invoking the bundled ct-solve C++ binary."""

from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path


def bundled_binary() -> Path:
    """Return path to the bundled ct-solve binary inside the ct package."""
    exe = "ct-solve.exe" if sys.platform == "win32" else "ct-solve"
    return Path(__file__).resolve().parent / "bin" / exe


def main() -> int:
    """Execute bundled ct-solve forwarding CLI arguments and stdio."""
    binary = bundled_binary()
    if not binary.is_file():
        sys.stderr.write(f"ct-solve binary not found at {binary}\n")
        return 1
    if sys.platform != "win32":
        os.execv(str(binary), [str(binary), *sys.argv[1:]])
    proc = subprocess.run([str(binary), *sys.argv[1:]], check=False)
    return int(proc.returncode)


if __name__ == "__main__":
    raise SystemExit(main())
