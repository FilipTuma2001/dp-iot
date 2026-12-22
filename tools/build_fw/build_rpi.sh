#!/bin/bash
# build_rpi.sh -- the frozen build of the node on the RPi5 (Docker), ONE
# command:   FW=12.0 bash ~/build_fw/build_rpi.sh      (FW=11.05e = default)
# Expects next to it: Dockerfile, build.sh, stage.py, manifest.py,
# mp_check.py, mp_vectors.json, src/ = the whitelisted sources (and for
# FW 12 cfg/config.py, only for the import test) -- build_on_rpi.ps1 on the
# PC sends exactly these. Result in ~/build_fw/out/:
# firmware_<FW>_<date>.uf2 + build_<FW>.txt. The first run builds the image
# (toolchain, MicroPython v1.28.0 + submodules, a reference build, the unix
# port): ~20-40 min and ~3 GB of disk; later runs only the frozen build
# (~3-5 min).
set -euo pipefail
cd "$(dirname "$0")"
FW="${FW:-11.05e}"
IMG="dpiot-fwbuild:$FW"

[ -d src ] || { echo "BUILD FAILED: src/ missing"; exit 1; }
for s in secrets.py config.py boot.py; do
    if [ -e "src/$s" ]; then
        echo "BUILD FAILED: src/$s must never be sent here -- removed"
        rm -f "src/$s"
        exit 1
    fi
done
CFG=()
if [ -f cfg/config.py ]; then
    CFG=(-v "$PWD/cfg:/cfg:ro")
fi

# APT_SNAPSHOT=none bash build_rpi.sh = the live bookworm mirror when
# snapshot.debian.org is down (the pinned gcc / cmake must still exist)
# MP_UNIX=0 = an image without the unix port (only with MP_CHECK=skip)
docker build ${APT_SNAPSHOT:+--build-arg APT_SNAPSHOT=$APT_SNAPSHOT} \
    ${MP_UNIX:+--build-arg MP_UNIX=$MP_UNIX} -t "$IMG" .
rm -rf out
mkdir out
docker run --rm -e FW="$FW" -e MP_CHECK="${MP_CHECK:-run}" \
    -v "$PWD/src:/src:ro" "${CFG[@]}" -v "$PWD/out:/out" "$IMG"
ls -l out
