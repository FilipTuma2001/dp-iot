#!/bin/bash
# build.sh -- runs INSIDE the build container (Dockerfile in this folder):
# the node's modules frozen into MicroPython (FW 11.05e: SPEC_fw1105e.md
# kap. 2; FW 12.0: SPEC_fw12_0 kap. 6).
#
#   /src   read-only mount: the whitelisted sources of fw/fw11 or fw/fw12
#   /cfg   read-only mount (FW 12): config.py of fw/fw12 -- ONLY for the
#          import test under the unix port, never staged or frozen
#   /bf    in the image: build.sh, stage.py, manifest.py, mp_check.py,
#          mp_vectors.json (this folder)
#   /out   mount, the result: firmware_<FW>_<YYYYMMDD>.uf2 + build_<FW>.txt
#
# FW=12.x builds the fw12 whitelist and runs mp_check.py first (MP_CHECK=skip
# skips it, the report says so). Any failed check = exit 1 and NOTHING in
# /out (stage.py writes it last).
set -euo pipefail

FW="${FW:-11.05e}"
BOARD="${BOARD:-RPI_PICO2_W}"
MP=/mp
W=/work
JOBS="${JOBS:-$(nproc)}"
UNIX_MP="$MP/ports/unix/build-standard/micropython"

rm -rf "${W:?}"/*
mkdir -p "$W" /out

# the clone is "--depth 1 --branch <tag>"; /mp_tag = what the image asked for
MP_TAG=$(git -C "$MP" describe --tags --exact-match 2>/dev/null || cat /mp_tag)
MP_DESC="$(git -C "$MP" describe --tags --always --dirty) $(git -C "$MP" rev-parse --short=12 HEAD)"
if [ "$MP_TAG" != "${MP_EXPECT:-v1.28.0}" ]; then
    echo "BUILD FAILED: MicroPython tag $MP_TAG, expected ${MP_EXPECT:-v1.28.0}"
    exit 1
fi

MP_CHECK_ARGS=()
case "$FW" in
12*)
    echo "== 0/3 MicroPython $MP_TAG unix port: import of every module (mp_check)"
    if [ "${MP_CHECK:-run}" = "skip" ]; then
        echo "mp_check SKIPPED (MP_CHECK=skip)" > "$W/mp_check.txt"
    elif [ ! -x "$UNIX_MP" ] || [ ! -f /cfg/config.py ]; then
        echo "mp_check FAILED: no unix port in the image or no /cfg/config.py" \
            > "$W/mp_check.txt"
    else
        mkdir -p "$W/mpsrc"
        cp /src/*.py "$W/mpsrc/"
        cp /cfg/config.py "$W/mpsrc/config.py"
        "$UNIX_MP" -X heapsize=8M /bf/mp_check.py "$W/mpsrc" \
            /bf/mp_vectors.json "$W/mpstub" > "$W/mp_check.txt" 2>&1 || true
        rm -rf "$W/mpsrc" "$W/mpstub"
    fi
    cat "$W/mp_check.txt"
    MP_CHECK_ARGS=(--mp-check "$W/mp_check.txt")
    ;;
esac

echo "== 1/3 stage (whitelist, secret check, fwbuild.py, manifest check)"
python3 /bf/stage.py stage --src /src --stage "$W/stage" \
    --manifest /bf/manifest.py --fw "$FW" --mp "$MP_TAG" --board "$BOARD"
head -n 2 /bf/manifest.py

echo "== 2/3 make (fresh BUILD dir -- cmake reads FROZEN_MANIFEST only there)"
make -C "$MP/ports/rp2" BOARD="$BOARD" BUILD="$W/build" \
    FROZEN_MANIFEST=/bf/manifest.py -j"$JOBS"

TC="$(arm-none-eabi-gcc --version | head -n 1)"
TC="$TC|$(cmake --version | head -n 1)"
TC="$TC|$(python3 --version 2>&1)"
TC="$TC|pico-sdk $(git -C "$MP/lib/pico-sdk" describe --tags --always 2>/dev/null || echo ?)"
TC="$TC|$(dpkg-query -W -f='${Package} ${Version}, ' gcc-arm-none-eabi libnewlib-arm-none-eabi libstdc++-arm-none-eabi-newlib cmake python3 git 2>/dev/null)"
TC="$TC|image $(cat /etc/debian_version 2>/dev/null) $(uname -m), apt snapshot ${APT_SNAPSHOT:-?}"

echo "== 3/3 checks (size <= 1536 KiB, UF2 span, frozen fwbuild in the image)"
python3 /bf/stage.py check --bin "$W/build/firmware.bin" \
    --uf2 "$W/build/firmware.uf2" --stage "$W/stage" --out /out \
    --fw "$FW" --mp "$MP_TAG" --mp-describe "$MP_DESC" --board "$BOARD" \
    --ref-bin "$MP/ports/rp2/build-$BOARD/firmware.bin" --toolchain "$TC" \
    "${MP_CHECK_ARGS[@]}"
cat "/out/build_$FW.txt"
