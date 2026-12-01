#!/usr/bin/env python3
"""Grass field model for VIO tests (numpy + Pillow).

    python3 src/sitl_launcher/tools/make_grass_field.py      # writes src/sitl_launcher/models/grass_field/
    python3 src/sitl_launcher/tools/make_grass_field.py --name grass_field_a2rl --area -90 10 -15 25

Procedural grass, 1 cm per pixel over --area (world x and y, multiples of 10 m), then plain grass of the
same mean colour 300 m around it. Same seed and area -> same texture.
"""
import argparse
import math
import os

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
MODELS = os.path.join(HERE, "..", "models")
MODEL = "grass_field"    # model name, also used in the texture URIs; main() sets it

TILE = 10.0              # m, piece of the ground texture built at a time
TILE_PX = 1024           # px per tile -> ~1 cm per pixel
X0, X1, Y0, Y1 = -25.0, 35.0, -25.0, 35.0     # detailed ground [m]; main() sets it
LOW_RES = 0.1            # m per sample of the large-scale variation
DETAIL = 2.5             # m, period of the fine grass detail (divides TILE)


def fractal(n, beta, rng, kmin=1.0, kmax=None, aniso=None):
    """Periodic n x n noise with power ~ 1/f^beta, zero mean, unit std."""
    kx = np.fft.fftfreq(n) * n
    KX, KY = np.meshgrid(kx, kx)
    if aniso is not None:                     # (angle, ratio): stretched along the angle
        c, s = math.cos(aniso[0]), math.sin(aniso[0])
        KX, KY = c * KX + s * KY, (-s * KX + c * KY) * aniso[1]
    k = np.hypot(KX, KY)
    amp = np.where(k >= kmin, np.maximum(k, 1e-9) ** (-beta / 2), 0.0)
    if kmax is not None:
        amp *= np.exp(-(k / kmax) ** 2)
    f = np.fft.ifft2(np.fft.fft2(rng.standard_normal((n, n))) * amp).real
    return (f - f.mean()) / (f.std() + 1e-12)


def save(img, path, q=88):
    Image.fromarray(np.clip(img, 0, 255).astype(np.uint8)).save(path, quality=q)


def blades(n, rng, count):
    """Short dark / light strokes, a rough stand-in for grass blades and their shadows (periodic)."""
    acc = np.zeros((n, n))
    for _ in range(count):
        ang = rng.uniform(0, math.pi)
        acc += fractal(n, 0.0, rng, kmin=n / 40, kmax=n / 6, aniso=(ang, 4.0))
    acc /= math.sqrt(count)
    return acc


def grass_detail(rng, n):
    """Luminance multiplier and colour shift of the fine grass detail, periodic over DETAIL metres."""
    lum = 0.10 * blades(n, rng, 4) + 0.05 * fractal(n, 1.0, rng, kmin=4)
    clover = fractal(n, 2.0, rng, kmin=6) > 1.6                  # small darker, bluer clumps
    lum -= 0.06 * clover
    dry = 0.5 * fractal(n, 1.5, rng, kmin=3)                       # yellowish blades
    return lum, dry


def large_scale(rng, size_m):
    """Fields over a size_m square from (X0, Y1) at LOW_RES: dryness, brightness, worn soil (row 0 = +y)."""
    n = int(round(size_m / LOW_RES))
    dry = 0.6 * fractal(n, 3.2, rng, kmin=2)
    bright = 0.05 * fractal(n, 3.0, rng, kmin=2)
    worn = np.clip(fractal(n, 3.4, rng, kmin=3) - 1.7, 0, None)   # rare bare-soil patches
    xs = X0 + (np.arange(n) + 0.5) * LOW_RES
    stripes = 0.025 * np.sign(np.sin(xs * math.pi / 5.0))[None, :]  # faint mowing stripes, 5 m
    return dict(dry=dry, bright=bright + stripes, worn=np.clip(worn, 0, 1))


def sample(field, xs, ys):
    """Bilinear sample of a large_scale field at world x (columns) and y (rows)."""
    n = field.shape[0]
    fx = np.clip((xs - X0) / LOW_RES - 0.5, 0, n - 1.001)
    fy = np.clip((Y1 - ys) / LOW_RES - 0.5, 0, n - 1.001)
    i0, j0 = fy.astype(int)[:, None], fx.astype(int)[None, :]
    wy, wx = (fy - fy.astype(int))[:, None], (fx - fx.astype(int))[None, :]
    return ((1 - wy) * (1 - wx) * field[i0, j0] + (1 - wy) * wx * field[i0, j0 + 1]
            + wy * (1 - wx) * field[i0 + 1, j0] + wy * wx * field[i0 + 1, j0 + 1])


def ground_tile(cx, cy, L, g_lum, g_dry):
    """RGB image of the tile centred at (cx, cy). Image row 0 is +y, column 0 is -x (gz plane UV)."""
    n = TILE_PX
    reps = int(round(TILE / DETAIL))
    gl, gd = (np.tile(a, (reps, reps)) for a in (g_lum, g_dry))
    px = TILE / n
    xs = cx - TILE / 2 + (np.arange(n) + 0.5) * px
    ys = cy + TILE / 2 - (np.arange(n) + 0.5) * px
    dry = np.clip(sample(L["dry"], xs, ys) + 0.35 * gd, -1.5, 2.0)
    bright = sample(L["bright"], xs, ys)
    worn = sample(L["worn"], xs, ys)

    lush = np.array([62, 96, 38.0])
    straw = np.array([128, 124, 66.0])
    soil = np.array([112, 92, 66.0])
    t = np.clip(0.25 + 0.25 * dry, 0, 1)[..., None]
    col = (1 - t) * lush + t * straw
    col = col * (1 + gl + bright)[..., None]
    w = np.clip(worn * 0.8, 0, 1)[..., None]
    return (1 - w) * col + w * soil * (1 + 0.7 * gl)[..., None]


def ground(rng, out):
    """One texture over the whole detailed area, built tile by tile to save memory. Separate tile textures
    would show lines at their borders (texture filtering mixes in the opposite edge)."""
    n = int(round(DETAIL / TILE * TILE_PX))
    g_lum, g_dry = grass_detail(rng, n)
    rng.standard_normal((3, n, n))           # unused draws, keep seed 7 = the texture the VIO flights used
    L = large_scale(rng, max(X1 - X0, Y1 - Y0))
    kx, ky = int(round((X1 - X0) / TILE)), int(round((Y1 - Y0) / TILE))
    img = np.zeros((ky * TILE_PX, kx * TILE_PX, 3), np.uint8)
    for i in range(kx):                      # columns, -x to +x
        for j in range(ky):                  # rows, +y to -y
            cx = X0 + (i + 0.5) * TILE
            cy = Y1 - (j + 0.5) * TILE
            img[j * TILE_PX:(j + 1) * TILE_PX, i * TILE_PX:(i + 1) * TILE_PX] = \
                np.clip(ground_tile(cx, cy, L, g_lum, g_dry), 0, 255)
    save(img, os.path.join(out, "ground.jpg"), q=85)
    # far ground: plain grass seen from far away (detail averages out), same mean colour
    m = 512
    far = img[::16, ::16].reshape(-1, 3).mean(0) * (1 + 0.06 * fractal(m, 3.0, rng, kmin=2))[..., None]
    save(far, os.path.join(out, "far_ground.jpg"))


def plane(name, x, y, z, w, h, tex):
    return (f'      <visual name="{name}"><cast_shadows>false</cast_shadows>'
            f"<pose>{x:.2f} {y:.2f} {z:.3f} 0 0 0.000</pose>"
            f"<geometry><plane><normal>0 0 1</normal><size>{w} {h}</size></plane></geometry>"
            "<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>0.03 0.03 0.03 1</specular>"
            f"<pbr><metal><albedo_map>model://{MODEL}/materials/textures/{tex}</albedo_map>"
            "<metalness>0.0</metalness><roughness>1.0</roughness></metal></pbr></material></visual>")


def main():
    global MODEL, X0, X1, Y0, Y1
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--area", type=float, nargs=4, default=[X0, X1, Y0, Y1], metavar=("X0", "X1", "Y0", "Y1"),
                    help="detailed ground, world frame [m], sides multiples of 10")
    ap.add_argument("--name", default=MODEL, help="model name, written to models/<name>/")
    a = ap.parse_args()
    MODEL, (X0, X1, Y0, Y1) = a.name, a.area
    for side in (X1 - X0, Y1 - Y0):
        if side <= 0 or abs(side / TILE - round(side / TILE)) > 1e-6:
            raise SystemExit(f"--area: sides must be positive multiples of {TILE:g} m")
    out = os.path.join(MODELS, MODEL)
    rng = np.random.default_rng(a.seed)
    tex = os.path.join(out, "materials", "textures")
    os.makedirs(tex, exist_ok=True)

    ground(rng, tex)
    cx, cy = (X0 + X1) / 2, (Y0 + Y1) / 2
    visuals = [plane("far_ground", cx, cy, 0.005, 600, 600, "far_ground.jpg"),   # 300 m of plain grass around
               plane("ground", cx, cy, 0.01, X1 - X0, Y1 - Y0, "ground.jpg")]

    with open(os.path.join(out, "model.sdf"), "w") as f:
        f.write('<?xml version="1.0"?>\n<!-- generated by src/sitl_launcher/tools/make_grass_field.py -->\n'
                f'<sdf version="1.9">\n  <model name="{MODEL}">\n    <static>true</static>\n    <link name="link">\n')
        f.write("\n".join(visuals) + "\n    </link>\n  </model>\n</sdf>\n")
    with open(os.path.join(out, "model.config"), "w") as f:
        f.write(f'<?xml version="1.0"?>\n<model>\n  <name>{MODEL}</name>\n  <version>1.0</version>\n'
                '  <sdf version="1.9">model.sdf</sdf>\n'
                '  <description>Visual-only outdoor field: grass.</description>\n</model>\n')
    print(f"-> {os.path.abspath(out)}")


if __name__ == "__main__":
    main()
