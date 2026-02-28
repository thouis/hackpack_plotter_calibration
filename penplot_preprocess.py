#!/usr/bin/env python3
"""
penplot_preprocess.py

Converts an image to pen plotter commands for the two-string wall plotter.

Output format (one command per pixel):
    u XNORM YNORM DDD
    d XNORM YNORM DDD

- XNORM and YNORM are integer normalized coordinates in [0, 10000].
- DDD is ink darkness [0=white, 255=black].
- The first command is always 'u' so the robot travels to the start point.
"""

import argparse
from pathlib import Path

from PIL import Image
import matplotlib.pyplot as plt
import matplotlib.collections as mc


def pixel_darkness(r, g, b):
    # ITU-R BT.601 luminance weights for perceptually correct greyscale.
    lum = int(round(0.299 * r + 0.587 * g + 0.114 * b))
    return 255 - lum


def to_norm(idx, span):
    if span <= 1:
        return 0
    return int(round(idx * 10000.0 / (span - 1)))


def generate_commands(img, threshold):
    w, h = img.size
    px = img.load()

    first = True
    for row in range(h):
        cols = range(w) if row % 2 == 0 else range(w - 1, -1, -1)
        y_norm = to_norm(row, h)
        for col in cols:
            r, g, b = px[col, row][:3]
            darkness = pixel_darkness(r, g, b)
            pen_down = darkness > threshold
            if first:
                pen_down = False
                first = False
            x_norm = to_norm(col, w)
            yield pen_down, x_norm, y_norm, darkness


def compact_commands(commands):
    """Drop redundant travel moves and duplicate coordinates."""
    compact = []
    pending_up = None

    for pen_down, x_norm, y_norm, darkness in commands:
        cmd = (pen_down, x_norm, y_norm, darkness)

        # Keep only the most recent travel target while we are in pen-up motion.
        if not pen_down:
            pending_up = cmd
            continue

        # Flush one travel command (if any) right before drawing resumes.
        if pending_up is not None:
            if not compact or (compact[-1][1], compact[-1][2]) != (pending_up[1], pending_up[2]):
                compact.append(pending_up)
            pending_up = None

        # Skip exact-position duplicates for draw commands.
        if compact and (compact[-1][1], compact[-1][2]) == (x_norm, y_norm):
            continue

        compact.append(cmd)

    # If no draw commands were emitted, keep at most one travel command.
    if not compact and pending_up is not None:
        compact.append(pending_up)

    return compact


def write_commands(commands, path):
    with open(path, 'w') as f:
        for pen_down, x_norm, y_norm, darkness in commands:
            tag = 'd' if pen_down else 'u'
            f.write(f"{tag} {x_norm:d} {y_norm:d} {darkness:3d}\n")


def show_source_image(img):
    fig, ax = plt.subplots(figsize=(6, 6), num="Source image")
    ax.imshow(img)
    ax.set_title("Source image")
    ax.axis('off')
    return fig


def show_draw_path(commands):
    up_segs = []
    down_segs = []

    prev = None
    for pen_down, x_norm, y_norm, _darkness in commands:
        pt = (x_norm / 10000.0, y_norm / 10000.0)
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

    ax.set_xlim(-0.02, 1.02)
    ax.set_ylim(-0.02, 1.02)
    ax.invert_yaxis()
    ax.set_aspect('equal')
    ax.set_title("Draw path (normalized)")
    ax.set_xlabel("X norm")
    ax.set_ylabel("Y norm")
    ax.legend(loc='lower right', fontsize='small')
    return fig


def main():
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)

    ap.add_argument('image', help='Input image file (BMP, PNG, JPEG, …)')
    ap.add_argument('-o', '--output', help='Output command file (default: <image>.plt)')
    ap.add_argument('--threshold', type=int, default=10, metavar='0-255',
                    help='Minimum ink darkness to draw a pixel (default: 10)')
    ap.add_argument('--no-preview', action='store_true',
                    help='Skip matplotlib preview windows (for headless / batch use)')

    args = ap.parse_args()

    img_path = Path(args.image)
    img = Image.open(img_path)
    if img.mode in ('RGBA', 'LA', 'P'):
        bg = Image.new('RGB', img.size, (255, 255, 255))
        bg.paste(img, mask=img.split()[-1] if 'A' in img.getbands() else None)
        img = bg
    img = img.convert('RGB')
    # Pad shorter axis with white so the image fits the square drawing window
    # without distortion.
    w_in, h_in = img.size
    if w_in != h_in:
        side = max(w_in, h_in)
        bg = Image.new('RGB', (side, side), (255, 255, 255))
        bg.paste(img, ((side - w_in) // 2, (side - h_in) // 2))
        img = bg
    w, h = img.size

    output_path = Path(args.output) if args.output else img_path.with_suffix('.plt')

    print(f"Image:         {img_path.name} ({w} x {h} px)")
    print("Coords:        normalized integer range [0, 10000]")
    print(f"Threshold:     {args.threshold}/255")

    raw_commands = list(generate_commands(img, args.threshold))
    commands = compact_commands(raw_commands)
    n_draw = sum(1 for pen_down, *_ in commands if pen_down)
    n_travel = len(commands) - n_draw

    write_commands(commands, output_path)
    print(f"Compaction:    {len(raw_commands):,} -> {len(commands):,} commands")
    print(f"Commands:      {n_draw:,} draw + {n_travel:,} travel = {len(commands):,} total")
    print(f"Output:        {output_path}")

    if not args.no_preview:
        show_source_image(img)
        show_draw_path(commands)
        plt.show()


if __name__ == '__main__':
    main()
