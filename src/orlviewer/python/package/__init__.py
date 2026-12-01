"""ORL headless authoring Python package.

Add the build ``python`` directory to ``PYTHONPATH``, then::

    import orlviewer
    session = orlviewer.Session()
    session.create_joint("root", (0, 1, 0))
"""

from __future__ import annotations

import os
import sys
from pathlib import Path


def _add_dll_directories() -> None:
    if sys.platform != "win32":
        return
    package_dir = Path(__file__).resolve().parent
    candidates: list[Path] = [package_dir]
    sidecar = package_dir / "_dll_dirs.txt"
    if sidecar.is_file():
        for line in sidecar.read_text(encoding="utf-8").splitlines():
            text = line.strip()
            if text:
                candidates.append(Path(text))
    extra = os.environ.get("ORL_PYTHON_DLL_DIRS", "")
    if extra:
        for part in extra.split(os.pathsep):
            part = part.strip()
            if part:
                candidates.append(Path(part))
    seen: set[str] = set()
    for path in candidates:
        resolved = str(path)
        if resolved in seen or not path.is_dir():
            continue
        seen.add(resolved)
        try:
            os.add_dll_directory(resolved)
        except (FileNotFoundError, OSError):
            pass


_add_dll_directories()

from ._orlviewer import *  # noqa: E402,F401,F403
from ._orlviewer import Session, ComponentRef  # noqa: E402
from .live import (
    LiveConflictError,
    LiveControlError,
    LiveSession,
    connect,
)

__all__ = [
    "Session",
    "ComponentRef",
    "LiveSession",
    "LiveControlError",
    "LiveConflictError",
    "connect",
]
