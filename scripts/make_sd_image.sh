#!/usr/bin/env bash
# Builds a FAT32 SD card image (MBR, one partition at 1 MiB) from local files
# for the emulator (./main --sd <image>). Nothing is downloaded except the
# Ubuntu packages dosfstools/mtools, which are installed into a throwaway
# container if they are not installed.
#
# Usage (from the repository root, on the host):
#   scripts/make_sd_image.sh <image> [size_mib=128] [sd_path=local_file ...]
#
# Each further argument copies a local file into the image, for example
#   scripts/make_sd_image.sh logs/sd/test.img 128 wiiu/payload.elf=sd/wiiu/payload.elf
#
# A complete Aroma SD card (all files below sd/wiiu, e.g. from an Aroma
# release) is built with
#   scripts/make_sd_image.sh logs/sd/aroma.img 256 \
#       $(cd sd && find wiiu -type f | sed 's|.*|&=sd/&|')
#
# sd:/wiiu/payload.elf must be the payload that PayloadFromRPX (Health &
# Safety) loads, i.e. PayloadLoaderPayload from Aroma. It is linked to
# 0x00800000-0x01000000, the only range PayloadFromRPX maps. The ELF that
# wut builds next to an RPX (e.g. EnvironmentLoader's payload.elf, linked
# to 0x02000000) is not such a payload and makes safe.rpx fault.
#
# An existing image is never overwritten; delete it (and <image>.overlay)
# yourself if you want to rebuild it.
set -eu

image=${1:?usage: make_sd_image.sh <image> [size_mib] [sd_path=local_file ...]}
size=${2:-128}
shift; [ $# -gt 0 ] && shift

if [ -e "$image" ]; then
	echo "$image already exists, not overwriting it" >&2
	exit 1
fi

# Everything is staged in a temporary directory that is mounted into the
# container; the finished image is moved to its destination afterwards.
stage=$(mktemp -d "${TMPDIR:-/tmp}/sdimage.XXXXXX")
trap 'rm -rf "$stage"' EXIT
mkdir -p "$stage/files"

list=""
i=0
for arg in "$@"; do
	dest=${arg%%=*}
	src=${arg#*=}
	if [ ! -f "$src" ]; then
		echo "missing local file: $src" >&2
		exit 1
	fi
	cp "$src" "$stage/files/$i"
	list="$list $i=$dest"
	i=$((i + 1))
done

hostdir=$(cd "$stage"; pwd -W 2>/dev/null || pwd) # Windows path under Git Bash
MSYS_NO_PATHCONV=1 docker run --rm -v "$hostdir:/stage" -w /stage \
	-e SIZE="$size" -e LIST="$list" ubuntu:24.04 bash -c '
set -eu
apt-get update -qq >/dev/null
apt-get install -y -qq dosfstools mtools fdisk >/dev/null
truncate -s ${SIZE}M sd.img
echo "2048,,c" | sfdisk -q sd.img
mkfs.vfat -F 32 -n WIIUSD --offset 2048 sd.img $(( (SIZE - 1) * 1024 )) >/dev/null
export MTOOLS_SKIP_CHECK=1
for entry in $LIST; do
	n=${entry%%=*}
	dest=${entry#*=}
	dir=$(dirname "$dest")
	path=""
	for part in $(echo "$dir" | tr / " "); do
		[ "$part" = "." ] && continue
		path="$path/$part"
		mmd -D s -i sd.img@@1M "::$path" 2>/dev/null || true
	done
	mcopy -i sd.img@@1M "files/$n" "::/$dest"
done
mdir -/ -i sd.img@@1M ::/
'

mkdir -p "$(dirname "$image")"
mv "$stage/sd.img" "$image"
sha1sum "$image"
