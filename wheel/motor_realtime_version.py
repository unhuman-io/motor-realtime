"""The version of the Python package: the MAJOR.MINOR.N that the CMake build gives the packages.

pyproject.toml names this as the provider of the version. N is the number of commits since
the tag of the minor version, so it needs the git history. Without it (a source archive, a
shallow clone) the version is that of the archive's PKG-INFO, or the minor version alone.
MOTOR_REALTIME_VERSION in the environment overrides all of it.
"""
import os
import re
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def dynamic_metadata(field, settings=None):
    if field != "version":
        raise RuntimeError("motor_realtime_version provides the version only")
    forced = os.environ.get("MOTOR_REALTIME_VERSION")
    if forced:
        return forced
    pkg_info = ROOT / "PKG-INFO"
    if pkg_info.exists():
        found = re.search(r"^Version: (\S+)$", pkg_info.read_text(), re.MULTILINE)
        if found:
            return found.group(1)
    cmake = (ROOT / "CMakeLists.txt").read_text()
    major = re.search(r'set\(VERSION_MAJOR "(\d+)"\)', cmake).group(1)
    minor = re.search(r'set\(VERSION_MINOR "(\d+)"\)', cmake).group(1)
    base = f"{major}.{minor}"
    try:
        count = subprocess.run(["git", "rev-list", f"{base}..", "--count"], cwd=ROOT, check=True,
                               capture_output=True, text=True).stdout.strip()
        return f"{base}.{int(count)}"
    except (OSError, subprocess.CalledProcessError, ValueError):
        return base
