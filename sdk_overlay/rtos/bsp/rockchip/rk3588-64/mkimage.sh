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
