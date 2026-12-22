include("$(BOARD_DIR)/manifest.py")
freeze("/work/stage")
# The frozen manifest of the node (SPEC_fw1105e.md kap. 2 bod 2; FW 12.0:
# SPEC_fw12_0 kap. 6), used by build.sh as FROZEN_MANIFEST. The FIRST line
# is mandatory: the board manifest carries _boot.py (mounts the FS), rp2.py,
# asyncio, bundle-networking, aioble -- without it the FS is not mounted.
# /work/stage = the whitelist of stage.py for the tree (fw11: main.py ->
# app.py + 9 modules; fw12: 36 modules) + the generated fwbuild.py;
# stage.py checks this file.
