#!/bin/sh
# Usage: check-abi.sh <kernel version>
# The module shares structures with the kernel's own gspca_main, but is built
# with the gspca.h of this repository. Fail if their layouts differ, since
# without CONFIG_MODVERSIONS the kernel would load the module and crash.
set -eu
kver=$1
here=$(cd "$(dirname "$0")/.." && pwd)
out=$here/abi-check
mkdir -p "$out"
stock=$(find "/lib/modules/$kver/kernel" -name 'gspca_main.ko*' | head -n 1)
[ -n "$stock" ] || { echo "check-abi: no gspca_main for $kver" >&2; exit 1; }
case $stock in
*.zst) zstd -dqc "$stock" >"$out/main.ko" ;;
*.xz) xz -dc "$stock" >"$out/main.ko" ;;
*.gz) gzip -dc "$stock" >"$out/main.ko" ;;
*) cat "$stock" >"$out/main.ko" ;;
esac

layout() {	# <struct> <module> <output>
	pahole --btf_base "/lib/modules/$kver/build/vmlinux" -C "$1" "$2" >"$3" || :
	grep -q 'size:' "$3" || {
		echo "check-abi: cannot read struct $1 in $2" >&2
		exit 1
	}
}

for s in gspca_dev sd_desc cam; do
	layout $s "$out/main.ko" "$out/$s.stock"
	layout $s "$here/gspca_zc3xx.ko" "$out/$s.ours"
	diff -u "$out/$s.stock" "$out/$s.ours" >&2 || {
		echo "check-abi: struct $s changed in $kver, gspca.h needs an update" >&2
		exit 1
	}
done
echo "check-abi: ok for $kver"
