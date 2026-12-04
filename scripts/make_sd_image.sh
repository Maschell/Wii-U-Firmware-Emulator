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
# or a local directory with everything below it (sd_dir=local_dir).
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
	if [ -d "$src" ]; then
		cp -r "$src" "$stage/files/$i"
	elif [ -f "$src" ]; then
		cp "$src" "$stage/files/$i"
	else
		echo "missing local file: $src" >&2
		exit 1
	fi
	list="$list $i=$dest"
	i=$((i + 1))
done

# Builds sd.img in the current directory from files/ ($SIZE, $LIST).
# The MBR (one FAT32-LBA partition, type 0x0C, from sector 2048 to the
# end) is written by hand, so no sfdisk is needed.
build='
set -eu
truncate -s ${SIZE}M sd.img
le32() { printf "%b" "$(printf "\\\\x%02x\\\\x%02x\\\\x%02x\\\\x%02x" $(($1 & 255)) $((($1 >> 8) & 255)) $((($1 >> 16) & 255)) $((($1 >> 24) & 255)))"; }
{ printf "\\x00\\xfe\\xff\\xff\\x0c\\xfe\\xff\\xff"; le32 2048; le32 $((SIZE * 2048 - 2048)); } |
	dd of=sd.img bs=1 seek=446 conv=notrunc status=none
printf "\\x55\\xaa" | dd of=sd.img bs=1 seek=510 conv=notrunc status=none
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
	if [ -d "files/$n" ]; then
		mmd -D s -i sd.img@@1M "::/$dest" 2>/dev/null || true
		mcopy -s -i sd.img@@1M "files/$n"/* "::/$dest/"
	else
		mcopy -i sd.img@@1M "files/$n" "::/$dest"
	fi
done
mdir -/ -i sd.img@@1M ::/
'

if command -v mkfs.vfat >/dev/null && command -v mcopy >/dev/null; then
	# Native, e.g. MSYS2 with dosfstools and mingw-w64-ucrt-x86_64-mtools
	(cd "$stage" && SIZE="$size" LIST="$list" bash -c "$build")
else
	hostdir=$(cd "$stage"; pwd -W 2>/dev/null || pwd) # Windows path under Git Bash
	MSYS_NO_PATHCONV=1 docker run --rm -v "$hostdir:/stage" -w /stage \
		-e SIZE="$size" -e LIST="$list" ubuntu:24.04 bash -c "
apt-get update -qq >/dev/null
apt-get install -y -qq dosfstools mtools >/dev/null
$build"
fi

mkdir -p "$(dirname "$image")"
mv "$stage/sd.img" "$image"
sha1sum "$image"
