# Camera capture and timestamp contract

`app/capture.hpp` provides a latest-frame API. `CameraCapture::start()` selects a
camera by `preferredName` (default `Usb HDCamera`, with JR1300 VID EBA4 fallback)
or an explicitly supplied device index. It does not silently select the laptop
camera when the fisheye is missing. `listDevices()` reports native formats.
`latest()` returns shared immutable RGBA storage; it never waits for a new frame.
The producer replaces a single slot, so a slow renderer skips old frames.

The mode selection prioritizes reaching the requested frame rate, then proximity
to the requested dimensions. Defaults are 640×480, requested 60 fps; the camera's
actual selected rate may be lower. `activeFormat()` reports the native camera
format, before decoding to RGBA. Changing camera mode requires recalibrating
latency, since exposure, USB payload and decoding time may change.

## Windows

The backend uses native Media Foundation's asynchronous source reader with
`MF_LOW_LATENCY`. It selects the native capture mode before requesting RGB32.
The callback copies to RGBA and posts the next read immediately. No application
frame queue is maintained. Windows/MF and the camera firmware can still buffer
frames; the application does not claim that USB capture is zero latency.

MF handles MJPEG decoding and YUV conversion. This first demonstrator therefore
includes CPU decode/conversion and one RGBA upload to Vulkan. The projection,
distortion and resampling pass can still execute entirely on the GPU.

Build link libraries: `mf mfplat mfreadwrite mfuuid ole32`, plus threads. With
MSYS2, add `C:\msys64\mingw64\bin` to PATH when building/running dynamic binaries.

MinGW also needs `uuid` for COM interface GUIDs.

```powershell
build/camera_probe.exe --output artifacts/camera_sample.ppm --seconds 5
build/camera_probe.exe --list
```

### Verified hardware on 2026-10-07

JR1300 `Usb HDCamera`, VID EBA4 / PID 1303, enumerated at index 0. It advertises
30 fps maximum, with 640×480 YUY2/MJPG/NV12 and larger modes up to 4032×3024.
The successful six-second native probe selected 640×480 / 30 fps YUY2 and
received 141 frames at 25.004 fps. Actual delivery can differ from advertised
rate because of exposure or firmware settings. Full modes/statistics are in
`artifacts/camera_probe.txt`, and the real raw fisheye image is saved as
`artifacts/camera_sample.png` / `.ppm`.

The optical circle is visibly cropped at the top/bottom and offset from exact
image center; `min(width,height)/2` would incorrectly discard usable pixels.
The sample suggests a circle near (296,225), radius approximately 265 pixels,
but these are visual startup estimates, not calibrated intrinsics.

Initial attempts returned `0xC00D3704` (`MF_E_HW_MFT_FAILED_START_STREAMING`)
while another camera session was active. Both native MF and an independent
DirectShow check failed. After the Windows Camera session released its handle,
the unchanged native capture succeeded; no device reset was required. Close
other camera previews before running the demo. A listed PnP device with status
OK does not guarantee that its capture stream is available.

## Linux / RK3588

The baseline uses V4L2 MMAP streaming and nonblocking dequeue. Every completed
buffer is drained; only the newest is converted before being returned to the
driver. YUYV works without additional libraries. MJPEG is available when built
with `DEMO_HAVE_JPEG` and linked to libjpeg (libjpeg-turbo is suitable).
The current backend supports single-plane UVC capture; it is not an RK ISP or
multi-planar camera backend. Permissions must allow reading/writing `/dev/videoN`.

For the embedded optimization phase, replace RGBA CPU conversion/upload with
DMA-BUF import into Vulkan and a YUV sampling shader, and evaluate Rockchip MPP
for MJPEG decode. This requires explicit driver/extension support and is not
implemented or advertised as verified by this demo.

## Time semantics

* `hostReceiptSeconds`: host `steady_clock` time when the decoded callback is
  entered (Windows), or the newest buffer is dequeued (Linux). Windows's timestamp
  therefore includes upstream decode delay; Linux's precedes application decode.
* `sourceTimestampSeconds`: Media Foundation's sample timestamp or V4L2's buffer
  timestamp. Its epoch must not be directly compared with `steady_clock` or MCU
  timestamps. `sourceTimestampValid` only indicates availability.
* Neither field is guaranteed to identify the middle of sensor exposure. Estimate
  the effective image time as receipt time minus a measured camera pipeline delay;
  calibrate it with motion and synchronized IMU samples.
* Probe `callback_to_poll_*` statistics measure availability/poll overhead only;
  they are **not** camera latency or motion-to-photon latency.

Reference APIs: [Microsoft Source Reader](https://learn.microsoft.com/en-us/windows/win32/medfound/source-reader),
[IMF2DBuffer::Lock2D](https://learn.microsoft.com/en-us/windows/win32/api/mfobjects/nf-mfobjects-imf2dbuffer-lock2d),
[Linux V4L2 streaming I/O](https://www.kernel.org/doc/html/latest/userspace-api/media/v4l/mmap.html).
