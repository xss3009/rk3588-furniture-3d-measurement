#! /bin/bash

export LC_ALL=C.UTF-8
export LANG=C.UTF-8

usage() {
	echo "usage: ./mkimage.sh [its]"
}

CUR_DIR=$(pwd)
TOOLS=$CUR_DIR/../tools
IMAGE=$(pwd)/Image

ITS=${1:-$IMAGE/amp_linux.its}
ITS_DIR=$(dirname "$ITS")
ITS_NAME=$(basename "$ITS")
VALIDATION_DTB=$(mktemp)
EXPECTED_LINUX_LOAD=0x02100000
EXPECTED_LINUX_LOAD_C=0x05480000

cleanup() {
	rm -f "$VALIDATION_DTB"
}
trap cleanup EXIT

if ! (cd "$ITS_DIR" && dtc -I dts -O dtb -o "$VALIDATION_DTB" "$ITS_NAME"); then
	echo "error: failed to parse $ITS for AMP layout validation" >&2
	exit 1
fi

LINUX_NODE_COUNT=$(fdtget -l "$VALIDATION_DTB" /configurations/conf 2>/dev/null |
	grep -Ec '^linux$' || true)
LINUX_CPU=$(fdtget -t x "$VALIDATION_DTB" /configurations/conf/linux cpu 2>/dev/null || true)
LINUX_LOAD=$(fdtget -t x "$VALIDATION_DTB" /configurations/conf/linux load 2>/dev/null || true)
LINUX_LOAD_C=$(fdtget -t x "$VALIDATION_DTB" /configurations/conf/linux load_c 2>/dev/null || true)

if [ "$LINUX_NODE_COUNT" -ne 1 ] ||
   [ "$LINUX_CPU" != "0" ] ||
   [ "0x0${LINUX_LOAD}" != "$EXPECTED_LINUX_LOAD" ] ||
   [ "0x0${LINUX_LOAD_C}" != "$EXPECTED_LINUX_LOAD_C" ]; then
	echo "error: $ITS must contain /configurations/conf/linux for CPU0 with load=$EXPECTED_LINUX_LOAD and load_c=$EXPECTED_LINUX_LOAD_C" >&2
	echo "       found linux nodes=$LINUX_NODE_COUNT cpu=${LINUX_CPU:-missing} load=${LINUX_LOAD:-missing} load_c=${LINUX_LOAD_C:-missing}" >&2
	exit 1
fi

IMAGE_ENTRY_COUNT=$(awk '
    /^[[:space:]]*images[[:space:]]*\{/ {
        in_images = 1
        depth = 1
        next
    }
    in_images {
        original = $0
        if ((depth == 1) &&
            (original ~ /^[[:space:]]*[[:alnum:]_-]+[[:space:]]*\{/)) {
            count++
        }
        opens = gsub(/\{/, "{", original)
        closes = gsub(/\}/, "}", original)
        depth += opens - closes
        if (depth <= 0) {
            print count + 0
            exit
        }
    }
' "$ITS")
AMP3_NODE_COUNT=$(grep -Ec '^[[:space:]]*amp3[[:space:]]*\{' "$ITS" || true)

if [ "$IMAGE_ENTRY_COUNT" -ne 1 ] || [ "$AMP3_NODE_COUNT" -ne 1 ]; then
	echo "error: $ITS must contain exactly one amp3 image and no kernel, ramdisk, or other payload" >&2
	echo "       found image entries=$IMAGE_ENTRY_COUNT amp3 nodes=$AMP3_NODE_COUNT" >&2
	exit 1
fi

AMP3_LOAD=$(awk '
    /amp3[[:space:]]*\{/ { in_amp3=1 }
    in_amp3 && /load[[:space:]]*=/ { print; exit }
    in_amp3 && /\};/ { in_amp3=0 }
' "$ITS")

if ! printf '%s\n' "$AMP3_LOAD" | grep -qi '0x01800000'; then
    echo "error: $ITS amp3 load address must be 0x01800000 for the current boot/FDT amp@1800000 reservation" >&2
    echo "       found: ${AMP3_LOAD:-missing amp3 load property}" >&2
    exit 1
fi

$TOOLS/mkimage -f "$ITS" -E -p 0x1c00 $IMAGE/amp.img

echo 'Image: amp.img is ready.'
