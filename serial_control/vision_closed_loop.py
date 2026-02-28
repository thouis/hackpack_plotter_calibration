#!/usr/bin/env python3
from __future__ import annotations

import argparse
import json
import re
import time
from dataclasses import dataclass
from pathlib import Path

from runner import SerialBridge, capture_image, detect_template, ts_now

ENC_RE = re.compile(r"^OK ENC\s+(-?\d+)\s+(-?\d+)$")


@dataclass
class Enc:
    left: int
    right: int


def parse_enc(raw: str) -> Enc:
    m = ENC_RE.match(raw.strip())
    if not m:
        raise RuntimeError(f"bad GETENC response: {raw}")
    return Enc(int(m.group(1)), int(m.group(2)))


def send_with_retry(bridge: SerialBridge, cmd: str, timeout_s: float, retries: int = 3):
    last_err = ""
    for _ in range(max(1, retries)):
        res = bridge.send_command(cmd, timeout_s=timeout_s)
        if res.ok:
            return res
        last_err = res.raw
        time.sleep(0.08)
    raise RuntimeError(f"{cmd} failed: {last_err}")


def get_enc(bridge: SerialBridge, timeout_s: float) -> Enc:
    res = send_with_retry(bridge, "GETENC", timeout_s=timeout_s, retries=4)
    return parse_enc(res.raw)


def gotoenc(bridge: SerialBridge, left: int, right: int, pwm: int, timeout_ms: int, timeout_s: float) -> None:
    cmd = f"GOTOENC {left} {right} {pwm} {timeout_ms}"
    _ = send_with_retry(
        bridge,
        cmd,
        timeout_s=max(timeout_s, timeout_ms / 1000.0 + 1.0),
        retries=2,
    )


def detect_center(image_out: Path, template: Path, ffmpeg_input: str, ffmpeg_bin: str, image_width: int, jpeg_quality: int) -> tuple[float, float, dict]:
    ok, msg = capture_image(image_out, ffmpeg_input, ffmpeg_bin, image_width, jpeg_quality)
    if not ok:
        raise RuntimeError(f"capture failed: {msg}")
    det = detect_template(image_out, template, stride=4, downsample=2)
    if not det.get("ok"):
        raise RuntimeError(f"detect failed: {det}")
    b = det["bbox"]
    cx = float(b["x"] + b["w"] * 0.5)
    cy = float(b["y"] + b["h"] * 0.5)
    return cx, cy, det


def log(path: Path, obj: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("a", encoding="utf-8") as f:
        f.write(json.dumps(obj) + "\n")


def main() -> int:
    ap = argparse.ArgumentParser(description="Closed-loop camera+encoder controller")
    ap.add_argument("--port", required=True)
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--template", type=Path, required=True)
    ap.add_argument("--image-out", type=Path, default=Path("latest.closed.jpg"))
    ap.add_argument("--ffmpeg-input", default="1")
    ap.add_argument("--ffmpeg-bin", default="ffmpeg")
    ap.add_argument("--image-width", type=int, default=640)
    ap.add_argument("--jpeg-quality", type=int, default=8)
    ap.add_argument("--target-x", type=float, required=True)
    ap.add_argument("--target-y", type=float, required=True)
    ap.add_argument("--tol", type=float, default=10.0)
    ap.add_argument("--max-steps", type=int, default=40)
    ap.add_argument("--pwm", type=int, default=95)
    ap.add_argument("--timeout-ms", type=int, default=6000)
    ap.add_argument("--probe-counts", type=int, default=120)
    ap.add_argument("--step-gain", type=float, default=0.35, help="counts per pixel")
    ap.add_argument("--max-delta-counts", type=int, default=500)
    ap.add_argument("--min-probe-px", type=float, default=4.0, help="Minimum camera displacement required to accept a probe")
    ap.add_argument("--log", type=Path, default=Path("closed_loop_log.jsonl"))
    args = ap.parse_args()

    bridge = SerialBridge(args.port, args.baud, timeout_s=1.5)

    # Base vectors (in encoder-count space):
    # horizontal: opposite motor changes, vertical: same-direction changes.
    vec_h = [args.probe_counts, -args.probe_counts]
    vec_v = [args.probe_counts, args.probe_counts]

    try:
        # Opening the port resets many Arduino boards; give firmware time to boot.
        time.sleep(1.2)

        # Warm up serial link; startup banners can consume first command slots.
        for _ in range(12):
            try:
                _ = send_with_retry(bridge, "PING", timeout_s=1.5, retries=1)
                _ = send_with_retry(bridge, "STATUS", timeout_s=1.5, retries=1)
                break
            except Exception:
                time.sleep(0.25)

        enc0 = get_enc(bridge, 1.5)
        cx0, cy0, det0 = detect_center(args.image_out, args.template, args.ffmpeg_input, args.ffmpeg_bin, args.image_width, args.jpeg_quality)
        print(f"[start] enc=({enc0.left},{enc0.right}) center=({cx0:.1f},{cy0:.1f}) conf={det0.get('confidence', 0):.3f}")
        log(args.log, {"ts": ts_now(), "event": "start", "enc": enc0.__dict__, "center": [cx0, cy0], "det": det0})

        # Learn horizontal/vertical sign with escalating probe size until visible movement.
        probe = args.probe_counts
        for attempt in range(4):
            vec_h = [probe, -probe]
            vec_v = [probe, probe]

            gotoenc(bridge, enc0.left + vec_h[0], enc0.right + vec_h[1], args.pwm, args.timeout_ms, 1.0)
            cx1, cy1, det1 = detect_center(args.image_out, args.template, args.ffmpeg_input, args.ffmpeg_bin, args.image_width, args.jpeg_quality)
            gotoenc(bridge, enc0.left, enc0.right, args.pwm, args.timeout_ms, 1.0)

            gotoenc(bridge, enc0.left + vec_v[0], enc0.right + vec_v[1], args.pwm, args.timeout_ms, 1.0)
            cx2, cy2, det2 = detect_center(args.image_out, args.template, args.ffmpeg_input, args.ffmpeg_bin, args.image_width, args.jpeg_quality)
            gotoenc(bridge, enc0.left, enc0.right, args.pwm, args.timeout_ms, 1.0)

            dxh, dyh = (cx1 - cx0), (cy1 - cy0)
            dxv, dyv = (cx2 - cx0), (cy2 - cy0)
            if max(abs(dxh), abs(dyh), abs(dxv), abs(dyv)) >= args.min_probe_px:
                if cx1 < cx0:
                    vec_h[0] = -vec_h[0]
                    vec_h[1] = -vec_h[1]
                if cy2 < cy0:
                    vec_v[0] = -vec_v[0]
                    vec_v[1] = -vec_v[1]
                break
            probe *= 2
            print(f"[learn] probe too small/noisy (dh=({dxh:.1f},{dyh:.1f}) dv=({dxv:.1f},{dyv:.1f})); retry probe={probe}")
        else:
            raise RuntimeError("Could not observe camera displacement during probe. Check template/camera.")
        print(
            "[learn] vec_h={} vec_v={} probe={} probe_h=({:.1f},{:.1f}) probe_v=({:.1f},{:.1f})".format(
                vec_h, vec_v, probe, cx1 - cx0, cy1 - cy0, cx2 - cx0, cy2 - cy0
            )
        )

        log(args.log, {
            "ts": ts_now(),
            "event": "learned_vectors",
            "vec_h": vec_h,
            "vec_v": vec_v,
            "probe": {"h": [cx1 - cx0, cy1 - cy0], "v": [cx2 - cx0, cy2 - cy0]},
        })

        for i in range(args.max_steps):
            enc = get_enc(bridge, 1.0)
            cx, cy, det = detect_center(args.image_out, args.template, args.ffmpeg_input, args.ffmpeg_bin, args.image_width, args.jpeg_quality)
            ex = args.target_x - cx
            ey = args.target_y - cy

            log(args.log, {
                "ts": ts_now(), "event": "state", "step": i,
                "enc": enc.__dict__, "center": [cx, cy], "error": [ex, ey], "det": det
            })

            if abs(ex) <= args.tol and abs(ey) <= args.tol:
                log(args.log, {"ts": ts_now(), "event": "done", "step": i})
                print(f"[done] step={i} center=({cx:.1f},{cy:.1f}) err=({ex:.1f},{ey:.1f})")
                return 0

            use_x = abs(ex) >= abs(ey)
            axis_err = ex if use_x else ey
            sign = 1 if axis_err > 0 else -1
            base = vec_h if use_x else vec_v

            mag = int(max(40, min(args.max_delta_counts, abs(axis_err) * args.step_gain)))
            scale = mag / float(max(1, args.probe_counts))

            dL = int(round(base[0] * scale * sign))
            dR = int(round(base[1] * scale * sign))

            tgtL = enc.left + dL
            tgtR = enc.right + dR

            enc_before = get_enc(bridge, 1.5)
            gotoenc(bridge, tgtL, tgtR, args.pwm, args.timeout_ms, 1.0)
            enc_after = get_enc(bridge, 1.5)

            cx_after, cy_after, det_after = detect_center(args.image_out, args.template, args.ffmpeg_input, args.ffmpeg_bin, args.image_width, args.jpeg_quality)
            ex_after = args.target_x - cx_after
            ey_after = args.target_y - cy_after

            improved = (abs(ex_after) + abs(ey_after)) < (abs(ex) + abs(ey))
            if not improved:
                # Flip that axis mapping if this move made things worse.
                base[0] = -base[0]
                base[1] = -base[1]
                print(
                    f"[flip] step={i} axis={'x' if use_x else 'y'} "
                    f"before=({ex:.1f},{ey:.1f}) after=({ex_after:.1f},{ey_after:.1f}) "
                    f"vec_h={vec_h} vec_v={vec_v}"
                )

            print(
                f"[step {i}] axis={'x' if use_x else 'y'} "
                f"center=({cx:.1f},{cy:.1f}) err=({ex:.1f},{ey:.1f}) "
                f"denc=({dL},{dR}) target=({tgtL},{tgtR}) "
                f"enc_before=({enc_before.left},{enc_before.right}) "
                f"enc_after=({enc_after.left},{enc_after.right}) "
                f"after=({cx_after:.1f},{cy_after:.1f}) err_after=({ex_after:.1f},{ey_after:.1f}) "
                f"improved={improved}"
            )

            log(args.log, {
                "ts": ts_now(), "event": "move", "step": i,
                "axis": "x" if use_x else "y", "delta": [dL, dR],
                "target_enc": [tgtL, tgtR],
                "before_err": [ex, ey], "after_err": [ex_after, ey_after],
                "improved": improved,
                "center_after": [cx_after, cy_after], "det_after": det_after,
                "vec_h": vec_h, "vec_v": vec_v,
            })

        print("[stop] MAX_STEPS_REACHED")
        return 2

    finally:
        bridge.close()


if __name__ == "__main__":
    raise SystemExit(main())
