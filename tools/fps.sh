#!/bin/sh
# Usage: fps.sh [WxH] [frames] [device] [out.mjpg]
# Stream and report frame rate, interval jitter, lost frames, frame size and
# the number of frames that fail to decode. Lost frames are counted from gaps in
# the timestamps: the sequence numbers do not show what the camera itself lost.
size=${1:-640x480}; n=${2:-300}; dev=${3:-$(readlink -f /dev/v4l/by-id/usb-046d_08ad-video-index0)}; out=${4:-}
tmp=$(mktemp); clip=${out:-$(mktemp)}
trap 'rm -f "$tmp"; [ -n "$out" ] || rm -f "$clip"' EXIT
v4l2-ctl -d "$dev" --set-fmt-video=width=${size%x*},height=${size#*x},pixelformat=JPEG \
	--stream-mmap=32 --stream-count="$n" --stream-to="$clip" --verbose >"$tmp" 2>&1
rate=$(v4l2-ctl -d "$dev" --get-parm | sed -n 's/.*per second: \([0-9.]*\).*/\1/p')
awk -v rate="${rate:-30}" '/bytesused:/ { for (i = 1; i < NF; i++) {
		if ($i == "ts:") t = $(i+1)
		if ($i == "bytesused:") b = $(i+1) }
	n++; if (n == 16) t0 = t			# skip start-up
	if (n > 1) { iv[n] = (t - p) * 1000; count[int(iv[n])]++ }
	if (n > 16) { d = (t - p) * 1000; if (d > max) max = d; if (min == 0 || d < min) min = d; B += b }
	p = t }
	END { if (n < 20) { print "no frames"; exit 1 }
	# frame time: nominal, or longer with a long exposure (lower quartile)
	for (ms = 0; seen < n / 4; ms++) seen += count[ms]
	frame = 1000 / rate; if (ms - 1 > frame) frame = ms - 1
	# frames come with the USB transfers, so allow 2 ms of jitter
	for (i in iv) if (iv[i] > 1.5 * frame + 2) lost += int(iv[i] / frame + 0.5) - 1
	printf "%.2f fps  interval %.0f..%.0f ms  lost %d/%d  mean %d bytes\n",
		(n - 16) / (t - t0), min, max, lost, n, B / (n - 16) }' "$tmp"
if command -v ffmpeg >/dev/null; then
	bad=$(ffmpeg -v warning -f mjpeg -i "$clip" -f null - 2>&1 | grep -cE 'error|invalid|overread|EOI|bad|corrupt')
	echo "decoder complaints: $bad"
fi
