#!/bin/sh
# Usage: fps.sh [WxH] [frames] [device] [out.mjpg]
# Stream and report frame rate, interval jitter, lost frames, frame size and
# the number of frames that fail to decode.
size=${1:-640x480}; n=${2:-300}; dev=${3:-$(readlink -f /dev/v4l/by-id/usb-046d_08ad-video-index0)}; out=${4:-}
tmp=$(mktemp); clip=${out:-$(mktemp)}
trap 'rm -f "$tmp"; [ -n "$out" ] || rm -f "$clip"' EXIT
v4l2-ctl -d "$dev" --set-fmt-video=width=${size%x*},height=${size#*x},pixelformat=JPEG \
	--stream-mmap=32 --stream-count="$n" --stream-to="$clip" --verbose >"$tmp" 2>&1
awk '/bytesused:/ { for (i = 1; i < NF; i++) {
		if ($i == "ts:") t = $(i+1); if ($i == "seq:") s = $(i+1)
		if ($i == "bytesused:") b = $(i+1) }
	n++; if (n == 16) { t0 = t; s0 = s }		# skip start-up
	if (n > 16) { d = (t - p) * 1000; if (d > max) max = d; if (min == 0 || d < min) min = d; B += b }
	p = t }
	END { if (n < 20) { print "no frames"; exit 1 }
	printf "%.2f fps  interval %.0f..%.0f ms  lost %d/%d  mean %d bytes\n",
		(n - 16) / (t - t0), min, max, (s - s0) - (n - 16), n, B / (n - 16) }' "$tmp"
if command -v ffmpeg >/dev/null; then
	bad=$(ffmpeg -v warning -f mjpeg -i "$clip" -f null - 2>&1 | grep -cE 'error|invalid|overread|EOI|bad|corrupt')
	echo "decoder complaints: $bad"
fi
