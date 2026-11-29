"""Maya startup hook for the ORL plugin."""

from __future__ import annotations

import maya.cmds as cmds


def _initialize_orl() -> None:
    cmds.evalDeferred(
        "import orl_menu; orl_menu.initialize_orl()",
        lowestPriority=True,
    )


_initialize_orl()

