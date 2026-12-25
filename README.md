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
4. **640x480 lost 2-3 frames every 2 s.** The bit rate control kept relaxing to
   a setting that had just overflowed the FIFO. It now backs
   off, and starts from the safe setting.
5. **Back to back frames were glued together.** The parser only knew a frame
   end at the end of a packet and a frame start at the start of one. When the
   camera is late both are in the middle of the same packet. This broke 1.5% of
   the frames at 60 fps. Markers are now found anywhere. `make check` fuzzes
   the parser in userspace.
6. **Uneven frame delivery.** URBs carry 4 or 8 ms of data, not 32 ms, so 30
   fps no longer alternates between 32 and 64 ms.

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

    ffplay -f v4l2 -framerate 30 -video_size 416x304 /dev/video0
    ffplay -f v4l2 -framerate 60 -video_size 208x152 /dev/video0

At 60 fps and more, ask for plenty of buffers (up to 32): frames are dropped
when the application has none free.

## Notes for whoever goes further

- `tools/zcreg.py` reads and writes bridge and sensor registers during
  streaming. **Do not write bridge register 0x0b** (test mode): it hangs the
  chip until a USB reset. 0x300-0x302 access the EEPROM, so leave them alone.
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
- Only tested on one camera. For other sensors, only the back off of change 4
  and the parser of change 5 are different.

## License

GPL-2.0, see [LICENSE](LICENSE), as for the Linux kernel driver this is based on,
by Michel Xhaard, Jean-Francois Moine and others. Some files also allow later
versions, see their SPDX lines.
