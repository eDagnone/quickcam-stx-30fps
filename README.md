# QuickCam Communicate STX at 30 fps

A patched Linux `gspca_zc3xx` driver for the Logitech QuickCam Communicate STX
(`046d:08ad`: Vimicro ZC030x bridge, Hynix HV7131R sensor). The base is the
driver from Linux v7.3.9, unmodified in the first commit.

## Result

Same dim scene, default settings, measured with `tools/fps.sh`:

| mode    | view                      | stock   | patched  |
|---------|---------------------------|---------|----------|
| 320x224 | full width, 7% less height| -       | 30.4 fps |
| 320x240 | full                      | 8.3 fps | 28.4 fps |
| 352x288 | center crop (55% width)   | -       | 35.1 fps |
| 416x304 | center crop (65% width)   | -       | 30.1 fps |
| 640x480 | full                      | 8.6 fps | 14.1 fps |

In bright light the stock driver reaches 28.5 and 14.3 fps in its two modes.
In the dark it was seen at 2.2 fps.

**640x480 at 30 fps is not possible with this hardware.** The bridge gives the
sensor a 24 MHz clock only while its 2:1 scaler is on, and 12 MHz otherwise.
The ZC0301Plus data sheet has the same limit: "VGA @ 15fps, CIF/SIF up to 30".

## What was wrong, and what changed

1. **Auto exposure slowed the camera down.** The stock tables let it stretch a
   frame to 0.5 s. It is now capped at the frame time of each mode. The price
   is a darker, or noisier, picture in the dark. To get the old behavior:
   `v4l2-ctl -c exposure_dynamic_framerate=1`.
2. **No mode could use the sensor's speed unscaled.** Frame time depends on the
   sensor window, so smaller windows are faster. Three modes were added.
3. **640x480 lost 2-3 frames every 2 s.** The bit rate control kept relaxing to
   a setting that had just overflowed the FIFO. It now backs off.
4. **Uneven frame delivery.** URBs carry 8 ms of data rather than 32 ms, so 30
   fps no longer alternates between 32 and 64 ms.

Frame time in sensor clocks (6 MHz unscaled, 12 MHz scaled):

    (height + 2) * (width + 208) + 2888

where width and height include a margin of 6 (unscaled) or 8 (scaled). This
matched the unscaled measurements to within 1%.

## Use

    make
    sudo rmmod gspca_zc3xx; sudo insmod ./gspca_zc3xx.ko   # until reboot
    sudo make install                                      # permanent

`make install` is for the running kernel only: run it again after a kernel
update. `sudo make uninstall` goes back to the stock driver.

Applications have to ask for a fast mode; many default to 640x480:

    ffplay -f v4l2 -framerate 30 -video_size 416x304 /dev/video0

## Notes for whoever goes further

- `tools/zcreg.py` reads and writes bridge and sensor registers during
  streaming. **Do not write bridge register 0x0b** (test mode): it hangs the
  chip until a USB reset. 0x300-0x302 access the EEPROM, so leave them alone.
- Bridge register 0x02: bit 4 = scaler and 24 MHz clock, bits 0-1 = clock
  divider. Bit 2 halves the clock when scaling and does nothing otherwise.
- Only bridge registers 0x00-0x0a were searched, bit by bit, for a way to get
  24 MHz without the scaler. None was found.
- The sensor refuses an hblank lower than 208.
- USB alternate setting 7 (1023 bytes) was refused by the AMD 400 series xHCI
  controller for lack of bandwidth, and the failure left the endpoint unusable
  until a USB reset. The driver stays on setting 6, as the stock one does.
- Only tested on one camera. Other sensors should only see change 3.
