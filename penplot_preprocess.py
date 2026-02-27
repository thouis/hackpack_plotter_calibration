#!/usr/bin/env python3
"""
penplot_preprocess.py

Converts an image to pen plotter commands for the two-string wall plotter.

Output format (one command per pixel):
    up   X.xxx Y.xxx DDD   — raise pen and move to (X, Y), pixel darkness DDD
    down X.xxx Y.xxx DDD   — lower pen and move to (X, Y), pixel darkness DDD

DDD is the ink darkness of the pixel at that position [0 = white, 255 = black].
The robot uses it to drive the pen style (dot duration, frequency, etc.).

Coordinate origin is at the left anchor point; X increases rightward,
Y increases downward. One image pixel maps to one millimetre on the wall.
The scan order is top-to-bottom zigzag (boustrophedon), left→right on
even rows and right→left on odd rows.

Requirements:
    pip install pillow matplotlib

Usage:
    python penplot_preprocess.py image.bmp [options]
    python penplot_preprocess.py image.bmp --preset medium -o drawing.plt
    python penplot_preprocess.py image.bmp --canvas-width 420 --center-height 300
"""

import argparse
from pathlib import Path

from PIL import Image
import matplotlib.pyplot as plt
import matplotlib.collections as mc


# ── Canvas presets matching config.h / README dimensions ─────────────────────

PRESETS = {
    'small':  dict(canvas_width=500  - 80, center_height=300),
    'medium': dict(canvas_width=750  - 80, center_height=350),
    'large':  dict(canvas_width=1250 - 80, center_height=425),
}


# ── Command generation ────────────────────────────────────────────────────────

def pixel_darkness(r, g, b):
    """Return ink intensity: 0 = white, 255 = black."""
    return 255 - (int(r) + int(g) + int(b)) // 3


def generate_commands(img, canvas_width, center_height, threshold):
    """
    Yield (pen_down, x_mm, y_mm) for every pixel in top-to-bottom zigzag
    order.  The very first command is always pen-up so the robot travels
    to the start position before drawing.

    canvas_width  — horizontal distance between anchor points, minus the
                    80 mm offset used in the presets (mm)
    center_height — depth of the image centre below the anchor bar (mm)
    threshold     — ink darkness [0-255] below which a pixel counts as white
    """
    w, h = img.size
    px = img.load()

    # Centering offsets: same arithmetic as Arduino centerXOffset / centerYOffset
    x0 = canvas_width / 2.0 - w / 2.0
    y0 = center_height - h / 2.0

    first = True
    for row in range(h):
        cols = range(w) if row % 2 == 0 else range(w - 1, -1, -1)
        for col in cols:
            r, g, b = px[col, row][:3]
            darkness = pixel_darkness(r, g, b)
            pen_down = darkness > threshold
            if first:
                pen_down = False   # always travel to the first point
                first = False
            yield pen_down, col + x0, row + y0, darkness


# ── File output ───────────────────────────────────────────────────────────────

def write_commands(commands, path):
    """Write commands to a text file."""
    with open(path, 'w') as f:
        for pen_down, x, y, darkness in commands:
            tag = 'down' if pen_down else 'up'
            f.write(f"{tag:4s} {x:9.3f} {y:9.3f} {darkness:3d}\n")


# ── Visualisation ─────────────────────────────────────────────────────────────

def show_source_image(img):
    """Display the source image in its own window."""
    fig, ax = plt.subplots(figsize=(6, 6), num="Source image")
    ax.imshow(img)
    ax.set_title("Source image")
    ax.axis('off')
    return fig


def show_draw_path(commands):
    """
    Display the plotter path in its own window.
    Pen-down (drawing) segments are solid black; pen-up (travel) segments
    are dashed light gray.
    """
    up_segs   = []
    down_segs = []

    prev = None
    for pen_down, x, y, _darkness in commands:
        pt = (x, y)
        if prev is not None:
            (down_segs if pen_down else up_segs).append([prev, pt])
        prev = pt

    fig, ax = plt.subplots(figsize=(6, 6), num="Draw path")

    if up_segs:
        ax.add_collection(mc.LineCollection(
            up_segs,
            colors='#cccccc', linewidths=0.4, linestyles='dashed',
            label='travel (pen up)'))

    if down_segs:
        ax.add_collection(mc.LineCollection(
            down_segs,
            colors='black', linewidths=0.6,
            label='draw (pen down)'))

    # Derive axis limits from the data so autoscale works with LineCollection
    all_pts = [pt for seg in (up_segs + down_segs) for pt in seg]
    if all_pts:
        xs = [p[0] for p in all_pts]
        ys = [p[1] for p in all_pts]
        pad = 5
        ax.set_xlim(min(xs) - pad, max(xs) + pad)
        ax.set_ylim(min(ys) - pad, max(ys) + pad)
        ax.invert_yaxis()   # canvas Y=0 is at the top

    ax.set_aspect('equal')
    ax.set_title("Draw path")
    ax.set_xlabel("X (mm)")
    ax.set_ylabel("Y (mm, downward)")
    ax.legend(loc='lower right', fontsize='small')
    return fig


# ── Entry point ───────────────────────────────────────────────────────────────

def main():
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)

    ap.add_argument('image',
                    help='Input image file (BMP, PNG, JPEG, …)')
    ap.add_argument('-o', '--output',
                    help='Output command file (default: <image>.plt)')
    ap.add_argument('--preset', choices=PRESETS, default='small',
                    metavar='PRESET',
                    help='Canvas size preset: small | medium | large  (default: small)')
    ap.add_argument('--canvas-width', type=float,
                    help='Canvas width in mm, overrides preset')
    ap.add_argument('--center-height', type=float,
                    help='Image centre depth below anchor bar in mm, overrides preset')
    ap.add_argument('--threshold', type=int, default=10, metavar='0-255',
                    help='Minimum ink darkness to draw a pixel (default: 10)')
    ap.add_argument('--no-preview', action='store_true',
                    help='Skip matplotlib preview windows (for headless / batch use)')

    args = ap.parse_args()

    # Load and normalise image
    img_path = Path(args.image)
    img = Image.open(img_path)
    # Composite transparent images onto a white background so transparent
    # pixels become white (no ink) rather than inheriting raw RGB channel values.
    if img.mode in ('RGBA', 'LA', 'P'):
        bg = Image.new('RGB', img.size, (255, 255, 255))
        bg.paste(img, mask=img.split()[-1] if 'A' in img.getbands() else None)
        img = bg
    img = img.convert('RGB')
    w, h = img.size

    # Canvas dimensions
    preset        = PRESETS[args.preset]
    canvas_width  = args.canvas_width  or preset['canvas_width']
    center_height = args.center_height or preset['center_height']

    # Output path
    output_path = Path(args.output) if args.output else img_path.with_suffix('.plt')

    print(f"Image:         {img_path.name}  ({w} × {h} px  →  {w} × {h} mm)")
    print(f"Canvas:        {canvas_width:.0f} mm wide, "
          f"image centre at {center_height:.0f} mm depth")
    print(f"Threshold:     {args.threshold}/255")

    # Generate, count, and write
    commands = list(generate_commands(img, canvas_width, center_height, args.threshold))
    n_draw   = sum(1 for pen_down, *_ in commands if pen_down)
    n_travel = len(commands) - n_draw

    write_commands(commands, output_path)
    print(f"Commands:      {n_draw:,} draw  +  {n_travel:,} travel  =  {len(commands):,} total")
    print(f"Output:        {output_path}")

    # Display
    if not args.no_preview:
        show_source_image(img)
        show_draw_path(commands)
        plt.show()


if __name__ == '__main__':
    main()
