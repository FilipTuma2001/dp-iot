# Build image for the node (FW 11.05e: SPEC_fw1105e.md kap. 2; FW 12.0:
# SPEC_fw12_0 kap. 6): MicroPython v1.28.0, board RPI_PICO2_W, the node's
# modules frozen (build.sh + stage.py); FW 12 is also tested under the unix
# port of the same tag (mp_check.py).
# Runs on RPi5 (aarch64) and on x86-64 (WSL / Docker Desktop) alike.
#
# Fixed versions:
#  * base image debian:bookworm-20251229-slim (tag checked 5. 11. 2026 for
#    amd64 and arm64);
#  * apt from snapshot.debian.org at APT_SNAPSHOT -> the same package
#    versions on every build (the installed versions go to build_*.txt);
#    APT_SNAPSHOT=none = the live bookworm mirror (if the snapshot server is
#    down; then only the pinned packages below are guaranteed);
#  * gcc-arm-none-eabi and cmake pinned to the bookworm versions;
#  * MicroPython = git tag MP_TAG, build.sh fails on any other tag.
#
# The image also builds the PLAIN firmware once (no node modules) -> the
# toolchain + submodules are cached and build_*.txt shows what freezing the
# node costs in flash.
FROM debian:bookworm-20251229-slim

ARG APT_SNAPSHOT=20251229T000000Z
ARG MP_TAG=v1.28.0
ARG BOARD=RPI_PICO2_W
ENV APT_SNAPSHOT=${APT_SNAPSHOT} MP_EXPECT=${MP_TAG} BOARD=${BOARD} \
    DEBIAN_FRONTEND=noninteractive \
    PICOTOOL_FETCH_FROM_GIT_PATH=/opt/picotool

RUN set -eu; \
    if [ "$APT_SNAPSHOT" != "none" ]; then \
        rm -f /etc/apt/sources.list.d/debian.sources; \
        printf '%s\n' \
          "deb [check-valid-until=no] http://snapshot.debian.org/archive/debian/$APT_SNAPSHOT bookworm main" \
          "deb [check-valid-until=no] http://snapshot.debian.org/archive/debian/$APT_SNAPSHOT bookworm-updates main" \
          "deb [check-valid-until=no] http://snapshot.debian.org/archive/debian-security/$APT_SNAPSHOT bookworm-security main" \
          > /etc/apt/sources.list; \
    fi; \
    apt-get -o Acquire::Retries=5 update; \
    apt-get install -y --no-install-recommends \
        gcc-arm-none-eabi=15:12.2.rel1-1 \
        libnewlib-arm-none-eabi \
        libstdc++-arm-none-eabi-newlib \
        cmake=3.25.1-1 \
        build-essential \
        python3 \
        git \
        ca-certificates; \
    rm -rf /var/lib/apt/lists/*

RUN git clone --depth 1 --branch "$MP_TAG" \
        https://github.com/micropython/micropython.git /mp \
 && echo "$MP_TAG" > /mp_tag \
 && make -C /mp/mpy-cross -j"$(nproc)" \
 && make -C /mp/ports/rp2 BOARD="$BOARD" submodules

# the reference build (also fetches + builds picotool for the RP2350 UF2)
RUN make -C /mp/ports/rp2 BOARD="$BOARD" -j"$(nproc)" \
 && ls -l /mp/ports/rp2/build-"$BOARD"/firmware.bin

# The unix port of the same tag: build.sh imports the FW 12 modules under it
# before freezing them (mp_check.py). Without libffi, berkeley-db and
# mbedtls: the test needs none of them, so no extra package is pinned.
# MP_UNIX=0 skips it (then only MP_CHECK=skip builds, "SKIPPED" in the
# report).
ARG MP_UNIX=1
RUN if [ "$MP_UNIX" = "1" ]; then \
        make -C /mp/ports/unix -j"$(nproc)" MICROPY_PY_FFI=0 \
            MICROPY_PY_BTREE=0 MICROPY_PY_SSL=0 MICROPY_SSL_MBEDTLS=0 \
     && /mp/ports/unix/build-standard/micropython -c \
            "import sys; print(sys.implementation)"; \
    fi

COPY build.sh stage.py manifest.py mp_check.py mp_vectors.json /bf/
RUN sed -i 's/\r$//' /bf/build.sh /bf/stage.py /bf/manifest.py \
        /bf/mp_check.py \
 && chmod +x /bf/build.sh
WORKDIR /work
ENTRYPOINT ["/bf/build.sh"]
