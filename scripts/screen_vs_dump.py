"""Compare a dumped display tensor with a device screenshot, pixel by pixel.

The display tensor is what the surface shader reads; the screenshot is what
the screen shows. If the downscale/letterbox/rotation are correct the two agree
(up to the shader's clamp and the swapchain's 8-bit rounding), so this is the
end-to-end check for the presentation path.

Usage:
  python3 scripts/screen_vs_dump.py DUMP.bin TENSOR_W TENSOR_H SHOT.png ROTATE

DUMP.bin   Display dump from the `softisp-burn-surface-dump` marker: either
           the NCHW f32 display tensor (legacy engines) or the packed BGRA
           staging AHB the surface presenter reads (u32 per pixel, detected
           by its 4 * W * H byte length).
TENSOR_W/H tensor size, from `surface pack: ... display WxH` in the app log.
SHOT.png   full-window screenshot, or `latest` for the newest one on the device.
ROTATE     rotation mode, from the same `surface pack:` line.

The surface shader clamps each tensor value to [0,1], maps it through the
letterbox transform and the rotation, and writes it to an Rgba8Unorm swapchain
(no gamma), so the expected screen value is round(clamp(v) * 255) for the
source pixel the shader indexes. The window origin inside the screenshot is
recovered from the image rect, so a status bar does not matter.

Everything runs locally: the screenshot and the tensor are captured imagery
and are never uploaded (AGENTS.md section 6).
"""

import struct
import sys
import zlib


def read_png(path):
    """Decode an 8-bit non-interlaced PNG into (width, height, channels, bytes)."""
    data = open(path, "rb").read()
    assert data[:8] == b"\x89PNG\r\n\x1a\n", "not a PNG"
    pos = 8
    idat = b""
    width = height = depth = ctype = None
    while pos < len(data):
        (length,) = struct.unpack(">I", data[pos:pos + 4])
        ctag = data[pos + 4:pos + 8]
        chunk = data[pos + 8:pos + 8 + length]
        pos += 12 + length
        if ctag == b"IHDR":
            width, height, depth, ctype, _, _, inter = struct.unpack(">IIBBBBB", chunk)
            assert depth == 8 and inter == 0, (depth, inter)
        elif ctag == b"IDAT":
            idat += chunk
        elif ctag == b"IEND":
            break
    channels = {0: 1, 2: 3, 3: 1, 4: 2, 6: 4}[ctype]
    raw = zlib.decompress(idat)
    stride = width * channels
    out = bytearray(height * stride)
    prev = bytearray(stride)
    p = 0
    for y in range(height):
        f = raw[p]
        p += 1
        line = bytearray(raw[p:p + stride])
        p += stride
        for i in range(stride):
            a = line[i - channels] if i >= channels else 0
            b = prev[i]
            c = prev[i - channels] if i >= channels else 0
            if f == 1:
                line[i] = (line[i] + a) & 255
            elif f == 2:
                line[i] = (line[i] + b) & 255
            elif f == 3:
                line[i] = (line[i] + (a + b) // 2) & 255
            elif f == 4:
                pp = a + b - c
                pa, pb, pc_ = abs(pp - a), abs(pp - b), abs(pp - c)
                pr = a if (pa <= pb and pa <= pc_) else (b if pb <= pc_ else c)
                line[i] = (line[i] + pr) & 255
        out[y * stride:(y + 1) * stride] = line
        prev = line
    return width, height, channels, out


def pixel(buf, channels, width, x, y):
    i = (y * width + x) * channels
    return buf[i], buf[i + 1], buf[i + 2]


def read_surface_capture(path):
    """Decode the app's presented-surface capture (magic 'SSPC' + w,h u32)."""
    data = open(path, "rb").read()
    if data[:4] != b"SSPC":
        raise SystemExit(f"{path} is neither a PNG nor a surface capture")
    width, height = struct.unpack("<II", data[4:12])
    pixels = data[12:]
    if len(pixels) != width * height * 4:
        raise SystemExit(
            f"surface capture has {len(pixels)} bytes, expected {width * height * 4}"
        )
    return width, height, 4, bytearray(pixels)


def read_image(path):
    if path.endswith(".bin"):
        return read_surface_capture(path)
    return read_png(path)


def latest_screenshot():
    import glob
    import os

    candidates = []
    for pattern in (
        "/sdcard/Pictures/Screenshots/*.png",
        "/sdcard/DCIM/Screenshots/*.png",
        "/data/data/com.termux/files/home/downloads/*.png",
    ):
        candidates.extend(glob.glob(pattern))
    if not candidates:
        raise SystemExit("no screenshot found; pass its path explicitly")
    return max(candidates, key=os.path.getmtime)


def main():
    if len(sys.argv) != 6:
        raise SystemExit(__doc__)
    dump_path, tw, th, shot_path, rotate = sys.argv[1:6]
    tw, th, rotate = int(tw), int(th), int(rotate)

    data = open(dump_path, "rb").read()
    n = tw * th
    if len(data) == 4 * n:
        # The surface path dumps the packed BGRA staging AHB: one word per
        # pixel, B | G<<8 | R<<16 | A<<24.
        words = struct.unpack("<%dI" % n, data)
        planes = [
            [((word >> 16) & 0xFF) / 255.0 for word in words],
            [((word >> 8) & 0xFF) / 255.0 for word in words],
            [(word & 0xFF) / 255.0 for word in words],
        ]
    else:
        vals = struct.unpack("<%df" % (len(data) // 4), data)
        if len(vals) != 3 * n:
            raise SystemExit(f"dump has {len(vals)} floats, expected {3 * n}")
        planes = [vals[i * n:(i + 1) * n] for i in range(3)]

    if shot_path == "latest":
        shot_path = latest_screenshot()
    sw, sh, channels, shot = read_image(shot_path)
    print(f"dump {tw}x{th} ({dump_path}), screenshot {sw}x{sh} ({shot_path}), rotate {rotate}")

    swapped = rotate in (1, 3)
    dst_w = th if swapped else tw
    dst_h = tw if swapped else th
    if shot_path.endswith(".bin"):
        # Surface capture: it is the whole window, so the exact transform the
        # shader used can be recomputed instead of guessed from the bars. That
        # matters for a high-frequency image, where a fraction of a pixel
        # flips whole samples.
        scale = min(sw / dst_w, sh / dst_h)
        off_x = (sw - dst_w * scale) / 2
        off_y = (sh - dst_h * scale) / 2
        print(f"window {sw}x{sh} (exact transform)")
    else:
        # Screenshot: find the image rect (non-black content) and recover the
        # window origin from it.
        minx, miny, maxx, maxy = sw, sh, -1, -1
        for y in range(sh):
            for x in range(sw):
                r, g, b = pixel(shot, channels, sw, x, y)
                if r > 8 or g > 8 or b > 8:
                    minx, maxx = min(minx, x), max(maxx, x)
                    miny, maxy = min(miny, y), max(maxy, y)
        print(f"image rect in screenshot x[{minx},{maxx}] y[{miny},{maxy}]")
        rect_w = maxx - minx + 1
        rect_h = maxy - miny + 1
        scale = min(rect_w / dst_w, rect_h / dst_h)
        off_x = minx + (rect_w - dst_w * scale) / 2
        off_y = miny + (rect_h - dst_h * scale) / 2
    print(f"dst {dst_w}x{dst_h} scale {scale:.6f} off ({off_x:.3f},{off_y:.3f})")

    def source(dx, dy):
        """Same index math as the surface fragment shader."""
        if rotate == 1:
            return dy, th - 1 - dx
        if rotate == 2:
            return tw - 1 - dx, th - 1 - dy
        if rotate == 3:
            return tw - 1 - dy, dx
        if rotate == 4:
            return tw - 1 - dx, dy
        if rotate == 5:
            return dx, th - 1 - dy
        return dx, dy

    expected_sum = [0.0, 0.0, 0.0]
    actual_sum = [0.0, 0.0, 0.0]
    errors = []
    samples = 0
    # Every column of every 7th row. A fixed step on both axes aliases a
    # periodic artifact whose period divides it (the 10 px stripe seen on
    # device matched the old ~9 px step almost exactly), while 7 is coprime
    # with plausible periods and every column is sampled anyway.
    for sy in range(int(off_y), int(off_y + dst_h * scale), 7):
        for sx in range(int(off_x), int(off_x + dst_w * scale)):
            # @builtin(position) is the pixel centre, and the shader blends
            # bilinearly: mirror both here or a high-frequency image reports a
            # huge per-pixel error despite correct means.
            fx = (sx + 0.5 - off_x + 0.5) / scale - 0.5
            fy = (sy + 0.5 - off_y + 0.5) / scale - 0.5
            fx = min(max(fx, 0.0), dst_w - 1.0)
            fy = min(max(fy, 0.0), dst_h - 1.0)
            x0, y0 = int(fx), int(fy)
            x1, y1 = min(x0 + 1, dst_w - 1), min(y0 + 1, dst_h - 1)
            tx, ty = fx - x0, fy - y0
            taps = [source(x0, y0), source(x1, y0), source(x0, y1), source(x1, y1)]
            if any(not (0 <= s[0] < tw and 0 <= s[1] < th) for s in taps):
                continue
            idx = [s[1] * tw + s[0] for s in taps]
            expected = []
            for c in range(3):
                top = planes[c][idx[0]] * (1 - tx) + planes[c][idx[1]] * tx
                bottom = planes[c][idx[2]] * (1 - tx) + planes[c][idx[3]] * tx
                expected.append(min(max(top * (1 - ty) + bottom * ty, 0.0), 1.0) * 255.0)
            actual = list(pixel(shot, channels, sw, sx, sy))
            for c in range(3):
                expected_sum[c] += expected[c]
                actual_sum[c] += actual[c]
                errors.append(abs(expected[c] - actual[c]))
            samples += 1

    if samples == 0:
        raise SystemExit("no overlapping samples; is the screenshot of this frame?")
    exp_mean = [s / samples for s in expected_sum]
    act_mean = [s / samples for s in actual_sum]
    print(f"samples {samples}")
    print(f"expected mean rgb [{exp_mean[0]:.1f},{exp_mean[1]:.1f},{exp_mean[2]:.1f}]")
    print(f"actual   mean rgb [{act_mean[0]:.1f},{act_mean[1]:.1f},{act_mean[2]:.1f}]")
    errors.sort()
    print(
        "abs error per channel: mean {:.1f} median {:.1f} p90 {:.1f} max {:.1f}".format(
            sum(errors) / len(errors),
            errors[len(errors) // 2],
            errors[int(len(errors) * 0.9)],
            errors[-1],
        )
    )
    # A channel permutation shows up as a large mean delta, the correct
    # mapping as a small one.
    for name, perm in (("rgb", (0, 1, 2)), ("bgr", (2, 1, 0)), ("grb", (1, 0, 2))):
        delta = sum(abs(act_mean[i] - exp_mean[perm[i]]) for i in range(3))
        print(f"mean match as {name}: total |delta| {delta:.1f}")


if __name__ == "__main__":
    main()
