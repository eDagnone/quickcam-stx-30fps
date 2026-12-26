# QuickCam Communicate STX at 30 fps

A patched Linux `gspca_zc3xx` driver for the Logitech QuickCam Communicate STX
(`046d:08ad`: Vimicro ZC030x bridge, Hynix HV7131R sensor). The base is the
driver from Linux v7.3.9, unmodified in the first commit.

## Modes

Measured with `tools/fps.sh` at default settings. The view is the part of the
sensor's width x height that the mode covers.

| mode    | view         | stock fps | patched fps |
|---------|--------------|-----------|-------------|
| 128x96  | 40% x 40%    | -         | 122         |
| 160x120 | 50% x 50%    | -         | 87.5        |
| 176x144 | 55% x 60%    | -         | 69.6        |
| 208x152 | 65% x 63%    | -         | 59.6        |
| 256x192 | 80% x 80%    | -         | 41.4        |
| 320x224 | 100% x 93%   | -         | 30.4        |
| 320x240 | full         | 4 to 28.5 | 28.4        |
| 352x288 | 55% x 60%    | -         | 35.1        |
| 416x304 | 65% x 63%    | -         | 30.1        |
| 640x224 | 100% x 47%   | -         | 29.8        |
| 640x480 | full         | 2 to 14.3 | 14.3        |

No frames are lost at these rates, except at sudden scene changes, see change 4.
The stock driver slows down as the light gets lower. Modes up to 320x240 go
through the bridge's 2:1 scaler, the others are unscaled.

**640x480 at 30 fps is not possible with this hardware.** The bridge gives the
sensor a 24 MHz clock only while its 2:1 scaler is on, and 12 MHz otherwise.
The ZC0301Plus data sheet has the same limit: "VGA @ 15fps, CIF/SIF up to 30".

## What was wrong, and what changed

1. **Auto exposure slowed the camera down.** The stock tables let it stretch a
   frame to 0.5 s. It is now capped at the frame time of each mode. To get the
   old behavior:
   `v4l2-ctl -c exposure_dynamic_framerate=1`.
2. **No mode could use the sensor's speed unscaled.** Frame time depends on the
   sensor window, so smaller windows are faster. Nine modes were added.
3. **The sensor's analog gain was never used.** It was fixed at 1.2x, of a
   possible 16.4x. It is now raised automatically when the exposure is at its
   cap, and can be set with the `gain` control when `gain_automatic=0`. More
   gain also means more noise.
4. **Detailed scenes lost frames, up to all of them.** The camera has no frame
   memory, only a small FIFO, so each row of blocks must go over USB (768
   bytes/ms) in the time its lines are read. At JPEG quality 75 a detailed scene
   needs more than that in every mode. The driver only reacted to overflows, by
   lowering a register that has no effect in the range used. Now the quality
   follows the scene:
   - The driver measures the USB load of each frame, and uses the best of six
     quality levels that fits, from 50 to 87. Ordinary scenes get 75 or 87. It
     goes down within a frame or two, and up in steps of 0.1 s or more.
     Streams start at the highest level, for applications that keep only the
     first frame.
   - If even the lowest level is too much (small text or noise all over the
     picture, in the 640 wide modes), the frame rate goes down instead: to 26 fps
     in 640x224 and 12.5 fps in 640x480 at worst.
   - A sudden change from a plain picture to such a scene can still cost one or
     two frames, or a few more in the 640 wide modes.

   `compression_quality` is the highest quality to use, 87 by default. For fewer
   lost frames at such changes, with visible blocks in the picture:
   `v4l2-ctl -c compression_quality=50`.
5. **Back to back frames were glued together.** The parser only knew a frame
   end at the end of a packet and a frame start at the start of one. When the
   camera is late both are in the middle of the same packet. This broke 1.5% of
   the frames at 60 fps. Markers are now found anywhere. `make check` fuzzes
   the parser in userspace.
6. **Uneven frame delivery.** URBs carry 4 or 8 ms of data, not 32 ms, so 30
   fps no longer alternates between 32 and 64 ms.
7. **Gaps after the first frames.** The camera already runs while it is being set
   up, so the first frames were old ones with others missing after them. They
   are now dropped until the frames are regular.

Frame time in sensor clocks (6 MHz unscaled, 12 MHz scaled):

    (height + 2) * (width + 208) + 2888

where width and height include a margin of 6 (unscaled) or 8 (scaled). This
matched the unscaled measurements to within 1%.

## Use

To try it until the next reboot:

    make
    sudo rmmod gspca_zc3xx; sudo insmod ./gspca_zc3xx.ko

To install it for good, with `dkms` and the kernel headers installed:

    sudo make install

This covers every installed kernel, and DKMS rebuilds the module when a kernel
is updated. If a new kernel changes the structures shared with `gspca_main`,
`tools/check-abi.sh` makes that build fail and the stock driver is used.
`sudo make uninstall` goes back to the stock driver.

After a change, raise the version in `dkms.conf` and `Makefile`, or run
`sudo make uninstall` first: DKMS does not rebuild a version it already has.

Applications have to ask for a fast mode; many default to 640x480:

    mpv av://v4l2:/dev/video0 --profile=low-latency --untimed \
        --opengl-swapinterval=0 --vulkan-swap-mode=mailbox --geometry=768x576 \
        --demuxer-lavf-o=input_format=mjpeg,video_size=208x152,framerate=60

Other fast modes are `video_size=416x304,framerate=30` and
`video_size=128x96,framerate=122`. A screen can not show more frames than its
refresh rate, so the last one needs more than 120 Hz.

Do not judge the frame rate with `ffplay`: it draws at most about 98 fps, as it
sleeps 10 ms between frames, and drops the others (`fd=` in its status line). It
drew 85 of 122 fps, and 53 of 60 fps. `mpv` with the options above draws them
all. `tools/fps.sh` measures the capture without a player.

At 60 fps and more, ask for plenty of buffers (up to 32): frames are dropped
when the application has none free.

## Notes for whoever goes further

- `tools/zcreg.py` reads and writes bridge and sensor registers during
  streaming. **Do not write bridge register 0x0b** (test mode): it hangs the
  chip until a USB reset. 0x300-0x302 access the EEPROM, so leave them alone.
- What the driver called BRC (register 0x07) makes no difference to the frame
  size from 0x01 to about 0x60, and leads to more overflows at 0 and above.
- Bridge register 0x08: bits 1-2 = quantization tables (0: quality 50, 1: 75),
  bit 0 = keep more small coefficients (same tables), bit 3 = no color (needs a
  JPEG header with one component).
- A change of register 0x08 is used from the next frame on, never within one.
  Bytes 10-11 of the header of each frame tell the tables it was made with (0:
  50, 1: 75, 2: 87), so the JPEG header can always match.
- Data needed with register 0x08 at 0 to 5, about the same ratios in all scenes:
  17 (no edge enhancement), 20, 29, 33, 47, 53.
- After a FIFO overflow the camera sends nothing until the next frame, which is
  a good one again if it fits.
- Bridge register 0x1c5: bit 0 = edge enhancement, about 10% of the frame size.
- The last 2 bytes of the header of each frame are a timestamp in ms, handy to
  find lost frames. The sequence number does not count them.
- A FIFO that fills up shows as a run of full USB packets. Up to 10 in a row are
  normal, and it overflowed after 13 or more.
- Bridge register 0x02: bit 4 = scaler and 24 MHz clock, bits 0-1 = clock
  divider. Bit 2 halves the clock when scaling and does nothing otherwise.
- What was tried to get 24 MHz without the scaler, without success: all values
  of register 0x02, all sensor types in 0x10, and single bit flips in
  0x00-0x3f (but 0x0b), 0x97-0xa6, 0x100-0x109, 0x119-0x11d, 0x1ab-0x1af and
  a few more. Switching the scaler bit during a frame does speed up the clock
  at once, but the scaler also acts at once and the frame is lost.
- Sensor types 0x10 and up halve the clock. Type 2 is for a sensor that gets
  its syncs from the bridge: avoid it, both chips would drive the same lines.
- The sensor ignores any write that makes hblank lower than 208.
- The scaler needs a margin of 8 lines and the unscaled modes one of 6. With
  less, no frame comes out.
- USB alternate setting 7 (1023 bytes) was refused by the AMD 400 series xHCI
  controller for lack of bandwidth, and the failure left the endpoint unusable
  until a USB reset. The driver stays on setting 6, as the stock one does.
- Only tested on one camera. For other sensors, only the parser of change 5 is
  different, and the bit rate control, which waits longer before it relaxes
  after an overflow.

## License

GPL-2.0, see [LICENSE](LICENSE), as for the Linux kernel driver this is based on,
by Michel Xhaard, Jean-Francois Moine and others. Some files also allow later
versions, see their SPDX lines.
