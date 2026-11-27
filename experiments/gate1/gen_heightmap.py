#!/usr/bin/env python3
"""Generate a reproducible fractal heightmap PNG for Gazebo Harmonic.

Gazebo needs a square greyscale image with 2^n + 1 pixels per side (129, 257, 513).
A flat circular pad at mid height is carved in the centre so the robot spawns safely.
Pixel value 0 maps to z = 0 and 255 maps to z = size_z, so the pad sits at 0.5 * size_z.

Only numpy is required (PNG is written with zlib, no Pillow).
"""
import argparse
import struct
import zlib

import numpy as np

PAD_LEVEL = 0.5  # fraction of size_z; make_world.py relies on this value


def write_png(path, arr):
    """Write an 8-bit greyscale (H x W) or RGB (H x W x 3) uint8 array as PNG."""
    arr = np.ascontiguousarray(arr, dtype=np.uint8)
    h, w = arr.shape[:2]
    color_type = 0 if arr.ndim == 2 else 2
    raw = b"".join(b"\x00" + arr[y].tobytes() for y in range(h))

    def chunk(tag, data):
        c = struct.pack(">I", len(data)) + tag + data
        return c + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

    png = b"\x89PNG\r\n\x1a\n"
    png += chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, color_type, 0, 0, 0))
    png += chunk(b"IDAT", zlib.compress(raw, 9))
    png += chunk(b"IEND", b"")
    with open(path, "wb") as f:
        f.write(png)


def value_noise(n, cells, rng):
    """Smooth value noise on an n x n grid with `cells` lattice cells per side."""
    grid = rng.random((cells + 1, cells + 1))
    x = np.linspace(0, cells, n)
    i = np.clip(np.floor(x).astype(int), 0, cells - 1)
    t = x - i
    t = t * t * (3 - 2 * t)  # smoothstep weights
    ty, tx = t[:, None], t[None, :]
    g00 = grid[np.ix_(i, i)]
    g10 = grid[np.ix_(i + 1, i)]
    g01 = grid[np.ix_(i, i + 1)]
    g11 = grid[np.ix_(i + 1, i + 1)]
    return (g00 * (1 - ty) * (1 - tx) + g10 * ty * (1 - tx)
            + g01 * (1 - ty) * tx + g11 * ty * tx)


def make_heightmap(n, seed, roughness, size_xy, pad_radius_m):
    if n < 3 or ((n - 1) & (n - 2)) != 0:
        raise ValueError(f"size must be 2^k + 1 (e.g. 129, 257), got {n}")
    rng = np.random.default_rng(seed)
    h = np.zeros((n, n))
    amp, total = 1.0, 0.0
    for cells in (4, 8, 16, 32):
        h += amp * value_noise(n, cells, rng)
        total += amp
        amp *= roughness
    h /= total
    h = (h - h.min()) / (h.max() - h.min())

    # Flat spawn pad in the centre, blended smoothly into the terrain.
    c = (n - 1) / 2
    yy, xx = np.mgrid[0:n, 0:n]
    r_m = np.hypot(xx - c, yy - c) * size_xy / (n - 1)
    blend = np.clip((r_m - pad_radius_m) / pad_radius_m, 0, 1)
    blend = blend * blend * (3 - 2 * blend)
    h = PAD_LEVEL * (1 - blend) + h * blend
    return np.round(h * 255).astype(np.uint8)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--size", type=int, default=129, help="pixels per side, 2^k + 1")
    p.add_argument("--seed", type=int, default=7)
    p.add_argument("--roughness", type=float, default=0.5,
                   help="amplitude ratio between octaves (higher = rougher)")
    p.add_argument("--size-xy", type=float, default=64.0, help="terrain width in m")
    p.add_argument("--pad-radius", type=float, default=3.0, help="flat spawn pad radius in m")
    p.add_argument("--out", default=None)
    a = p.parse_args()
    out = a.out or f"terrain_{a.size}_s{a.seed}.png"
    write_png(out, make_heightmap(a.size, a.seed, a.roughness, a.size_xy, a.pad_radius))
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
