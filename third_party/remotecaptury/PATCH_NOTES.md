# remotecaptury 1.1.0 + ExosqueletonPrototype patch (`1.1.0+exo1`)

Source: `remotecaptury` 1.1.0 from PyPI (The Captury GmbH, BSD-2-Clause, see
`license.txt`). Upstream: https://github.com/thecaptury/RemoteCaptury

## Why patched
The stock Python wrapper only reports how many joints an actor has. The
`captury_bridge` ROS node needs each joint's name, parent and bone type to find
the left hand, draw the bones and compute joint angles.

## Change
`src/RemoteCapturyPython.cpp`, `actorToDict()`: actors returned by
`get_actors()` / `get_actor()` now include

    "joints": [{"name": str, "parent": int (-1 = root), "boneType": int}, ...]

`boneType` follows `CapturyBoneType` in `src/captury/PublicStructs.h`
(e.g. 8 = LEFT_WRIST, 36 = RIGHT_WRIST). Version set to `1.1.0+exo1`.

## Install (each machine that runs the bridge)

    cd third_party/remotecaptury
    pip install --user .
    python3 -c "import remotecaptury; print(remotecaptury.__version__)"   # 1.1.0+exo1

Without the patch the bridge still runs, falling back to fixed joint indices
49-70 (no bones, no angles).

## Change 2: `enablePrintf(on)`
Exposes `Captury_enablePrintf` so Python can silence the library's console
logging (the clock sync prints several lines per second). Usage:
`rc.enablePrintf(0)` after `connect()`.
