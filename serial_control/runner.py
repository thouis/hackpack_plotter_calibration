#!/usr/bin/env python3
"""
serial_control runner

Primary loop:
- read queued instructions from a JSONL file
- send translated commands to the serial_control sketch
- collect OK/ERR responses
- capture a camera snapshot with ffmpeg
- write per-step results and a latest-state JSON

Instruction file format (JSONL, one object per line):
  {"cmd":"PING"}
  {"cmd":"STATUS"}
  {"cmd":"SETSIZE","size":0}
  {"cmd":"PEN","mode":"UP"}
  {"cmd":"PEN","angle":45}
  {"cmd":"GOTO","x":5000,"y":3000,"pen":"D","wait":true}
  {"cmd":"HOME","wait":true}
  {"cmd":"MOTOR","side":"L","speed":120}
  {"cmd":"JOGMS","side":"R","speed":100,"ms":300}
  {"cmd":"JOGDELTA","side":"L","speed":100,"counts":200}
  {"cmd":"STEP","side":"B","dir":"OUT","pwm":120,"counts":800,"timeout_ms":15000}
  {"cmd":"GOTOENC","left":1000,"right":-800,"pwm":120,"timeout_ms":15000}
  {"cmd":"SETFLIP","mr":0,"ml":1,"er":0,"el":1}
  {"cmd":"LOADCAL"}
  {"cmd":"SAVECAL"}
  {"cmd":"STOP"}

Run example:
  python3 runner.py \
    --port /dev/cu.usbserial-110 \
    --instructions instructions.jsonl \
    --results results.jsonl \
    --state state.json \
    --image-out latest.jpg
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any

import numpy as np

try:
    import serial  # type: ignore
except ImportError:
    serial = None

try:
    from PIL import Image  # type: ignore
except ImportError:
    Image = None


def ts_now() -> str:
    return datetime.now().astimezone().isoformat(timespec="seconds")


@dataclass
class SerialResult:
    ok: bool
    raw: str
    latency_ms: int


class SerialBridge:
    def __init__(self, port: str, baud: int, timeout_s: float) -> None:
        if serial is None:
            raise RuntimeError(
                "pyserial is required. Install with: pip install pyserial"
            )
        self._ser = serial.Serial(port=port, baudrate=baud, timeout=timeout_s)

    def close(self) -> None:
        if self._ser and self._ser.is_open:
            self._ser.close()

    def send_command(self, line: str, timeout_s: float) -> SerialResult:
        payload = (line.strip() + "\n").encode("utf-8")
        self._ser.reset_input_buffer()
        start = time.monotonic()
        self._ser.write(payload)
        self._ser.flush()

        deadline = start + timeout_s
        last_line = ""
        while time.monotonic() < deadline:
            raw = self._ser.readline()
            if not raw:
                continue
            msg = raw.decode("utf-8", errors="replace").strip()
            if not msg:
                continue
            last_line = msg
            if msg.startswith("OK"):
                return SerialResult(
                    ok=True,
                    raw=msg,
                    latency_ms=int((time.monotonic() - start) * 1000),
                )
            if msg.startswith("ERR"):
                return SerialResult(
                    ok=False,
                    raw=msg,
                    latency_ms=int((time.monotonic() - start) * 1000),
                )

        return SerialResult(
            ok=False,
            raw=f"ERR TIMEOUT (last='{last_line}')" if last_line else "ERR TIMEOUT",
            latency_ms=int((time.monotonic() - start) * 1000),
        )


def normalize_bool(v: Any, default: bool = False) -> bool:
    if isinstance(v, bool):
        return v
    if isinstance(v, str):
        return v.strip().lower() in {"1", "true", "yes", "y", "on", "wait"}
    if isinstance(v, (int, float)):
        return bool(v)
    return default


def build_serial_command(inst: dict[str, Any]) -> str:
    if "cmd" not in inst:
        raise ValueError("instruction missing 'cmd'")

    cmd = str(inst["cmd"]).strip().upper()

    if cmd in {"PING", "HELP", "STATUS", "GETENC", "LOADCAL", "SAVECAL", "STOP"}:
        return cmd

    if cmd == "SETSIZE":
        size = int(inst.get("size"))
        if size not in (0, 1, 2):
            raise ValueError("SETSIZE requires size in {0,1,2}")
        return f"SETSIZE {size}"

    if cmd == "SETFLIP":
        mr = int(inst.get("mr"))
        ml = int(inst.get("ml"))
        er = int(inst.get("er"))
        el = int(inst.get("el"))
        for name, val in (("mr", mr), ("ml", ml), ("er", er), ("el", el)):
            if val not in (0, 1):
                raise ValueError(f"SETFLIP '{name}' must be 0 or 1")
        return f"SETFLIP {mr} {ml} {er} {el}"

    if cmd == "PEN":
        if "angle" in inst:
            angle = int(inst["angle"])
            if not (0 <= angle <= 180):
                raise ValueError("PEN angle must be in 0..180")
            return f"PEN {angle}"
        mode = str(inst.get("mode", "")).strip().upper()
        if mode not in {"UP", "DOWN"}:
            raise ValueError("PEN requires mode UP/DOWN or angle")
        return f"PEN {mode}"

    if cmd == "GOTO":
        x = int(inst.get("x"))
        y = int(inst.get("y"))
        if not (-4000 <= y <= 10000):
            raise ValueError("GOTO y must be in -4000..10000")
        parts = ["GOTO", str(x), str(y)]
        if "pen" in inst:
            p = str(inst["pen"]).strip().upper()
            if p not in {"U", "D"}:
                raise ValueError("GOTO pen must be U or D")
            parts.append(p)
        if normalize_bool(inst.get("wait", False)):
            parts.append("WAIT")
        return " ".join(parts)

    if cmd == "HOME":
        if normalize_bool(inst.get("wait", False)):
            return "HOME WAIT"
        return "HOME"

    if cmd == "MOTOR":
        side = str(inst.get("side", "")).strip().upper()
        speed = int(inst.get("speed"))
        if side not in {"L", "R"}:
            raise ValueError("MOTOR side must be L or R")
        if not (-255 <= speed <= 255):
            raise ValueError("MOTOR speed must be in -255..255")
        return f"MOTOR {side} {speed}"

    if cmd == "JOGMS":
        side = str(inst.get("side", "")).strip().upper()
        speed = int(inst.get("speed"))
        ms = int(inst.get("ms"))
        if side not in {"L", "R"}:
            raise ValueError("JOGMS side must be L or R")
        if not (-255 <= speed <= 255):
            raise ValueError("JOGMS speed must be in -255..255")
        if ms <= 0:
            raise ValueError("JOGMS ms must be > 0")
        return f"JOGMS {side} {speed} {ms}"

    if cmd == "JOGDELTA":
        side = str(inst.get("side", "")).strip().upper()
        speed = int(inst.get("speed"))
        counts = int(inst.get("counts"))
        if side not in {"L", "R"}:
            raise ValueError("JOGDELTA side must be L or R")
        if not (-255 <= speed <= 255):
            raise ValueError("JOGDELTA speed must be in -255..255")
        if counts <= 0:
            raise ValueError("JOGDELTA counts must be > 0")
        return f"JOGDELTA {side} {speed} {counts}"

    if cmd == "STEP":
        side = str(inst.get("side", "")).strip().upper()
        direction = str(inst.get("dir", "")).strip().upper()
        pwm = int(inst.get("pwm"))
        counts = int(inst.get("counts"))
        if side not in {"L", "R", "B"}:
            raise ValueError("STEP side must be L, R, or B")
        if direction not in {"IN", "OUT"}:
            raise ValueError("STEP dir must be IN or OUT")
        if not (1 <= pwm <= 255):
            raise ValueError("STEP pwm must be in 1..255")
        if counts <= 0:
            raise ValueError("STEP counts must be > 0")
        parts = ["STEP", side, direction, str(pwm), str(counts)]
        if "timeout_ms" in inst:
            timeout_ms = int(inst["timeout_ms"])
            if not (50 <= timeout_ms <= 120000):
                raise ValueError("STEP timeout_ms must be in 50..120000")
            parts.append(str(timeout_ms))
        return " ".join(parts)

    if cmd == "GOTOENC":
        left = int(inst.get("left"))
        right = int(inst.get("right"))
        pwm = int(inst.get("pwm"))
        if not (1 <= pwm <= 255):
            raise ValueError("GOTOENC pwm must be in 1..255")
        parts = ["GOTOENC", str(left), str(right), str(pwm)]
        if "timeout_ms" in inst:
            timeout_ms = int(inst["timeout_ms"])
            if not (50 <= timeout_ms <= 120000):
                raise ValueError("GOTOENC timeout_ms must be in 50..120000")
            parts.append(str(timeout_ms))
        return " ".join(parts)

    raise ValueError(f"unsupported cmd '{cmd}'")


def capture_image(
    image_out: Path,
    ffmpeg_input: str,
    ffmpeg_bin: str,
    image_width: int,
    jpeg_quality: int,
) -> tuple[bool, str]:
    image_out.parent.mkdir(parents=True, exist_ok=True)
    cmd = [
        ffmpeg_bin,
        "-y",
        "-framerate",
        "30",
        "-f",
        "avfoundation",
        "-i",
        ffmpeg_input,
        "-vf",
        f"scale={image_width}:-1",
        "-q:v",
        str(jpeg_quality),
        "-frames:v",
        "1",
        str(image_out),
    ]
    proc = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    if proc.returncode == 0:
        return True, "OK"

    tail = (proc.stderr or proc.stdout or "").strip().splitlines()
    msg = tail[-1] if tail else "ffmpeg failed"
    return False, msg


def _load_gray(path: Path) -> np.ndarray:
    if Image is None:
        raise RuntimeError("Pillow is required for template matching")
    img = Image.open(path).convert("L")
    return np.asarray(img, dtype=np.uint8)


def detect_template(
    image_path: Path,
    template_path: Path,
    stride: int,
    downsample: int,
) -> dict[str, Any]:
    if not template_path.exists():
        return {"ok": False, "error": f"template_not_found:{template_path}"}

    try:
        img = _load_gray(image_path)
        tpl = _load_gray(template_path)
    except Exception as e:
        return {"ok": False, "error": f"template_load_error:{e}"}

    ds = max(int(downsample), 1)
    if ds > 1:
        img = img[::ds, ::ds]
        tpl = tpl[::ds, ::ds]

    h, w = img.shape
    th, tw = tpl.shape
    if th <= 0 or tw <= 0 or h < th or w < tw:
        return {"ok": False, "error": "template_larger_than_image"}

    step = max(int(stride), 1)
    best_mad = float("inf")
    best_xy = (0, 0)
    tpl_i16 = tpl.astype(np.int16)

    for y in range(0, h - th + 1, step):
        row = img[y : y + th]
        for x in range(0, w - tw + 1, step):
            patch = row[:, x : x + tw].astype(np.int16)
            mad = float(np.mean(np.abs(patch - tpl_i16)))
            if mad < best_mad:
                best_mad = mad
                best_xy = (x, y)

    x_ds, y_ds = best_xy
    # Convert from average absolute difference to a rough confidence score.
    confidence = max(0.0, min(1.0, 1.0 - (best_mad / 255.0)))
    return {
        "ok": True,
        "confidence": round(confidence, 4),
        "mad": round(best_mad, 2),
        "bbox": {
            "x": int(x_ds * ds),
            "y": int(y_ds * ds),
            "w": int(tw * ds),
            "h": int(th * ds),
        },
    }


def read_new_instructions(path: Path, start_line: int) -> tuple[list[dict[str, Any]], int]:
    if not path.exists():
        return [], start_line

    lines = path.read_text(encoding="utf-8").splitlines()
    out: list[dict[str, Any]] = []
    idx = start_line
    while idx < len(lines):
        raw = lines[idx].strip()
        idx += 1
        if not raw or raw.startswith("#"):
            continue
        obj = json.loads(raw)
        if not isinstance(obj, dict):
            raise ValueError(f"line {idx}: instruction must be a JSON object")
        out.append(obj)
    return out, len(lines)


def append_jsonl(path: Path, obj: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("a", encoding="utf-8") as f:
        f.write(json.dumps(obj, separators=(",", ":")) + "\n")


def write_state(path: Path, obj: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(obj, indent=2) + "\n", encoding="utf-8")
    os.replace(tmp, path)


def process_instruction(
    bridge: SerialBridge,
    inst: dict[str, Any],
    serial_timeout_s: float,
) -> dict[str, Any]:
    out: dict[str, Any] = {
        "ts": ts_now(),
        "instruction": inst,
    }

    try:
        line = build_serial_command(inst)
        out["serial_command"] = line
    except Exception as e:
        out["serial"] = {"ok": False, "raw": f"ERR BUILD {e}", "latency_ms": 0}
        return out

    res = bridge.send_command(line, timeout_s=serial_timeout_s)
    out["serial"] = {
        "ok": res.ok,
        "raw": res.raw,
        "latency_ms": res.latency_ms,
    }

    # Pull status after each command for current pose/motion context.
    st = bridge.send_command("STATUS", timeout_s=serial_timeout_s)
    out["status"] = {
        "ok": st.ok,
        "raw": st.raw,
        "latency_ms": st.latency_ms,
    }
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description="Serial control event loop for penplot robot")
    ap.add_argument("--port", required=True, help="Serial port, e.g. /dev/cu.usbserial-110")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--instructions", required=True, type=Path, help="JSONL instruction queue")
    ap.add_argument("--results", default=Path("results.jsonl"), type=Path)
    ap.add_argument("--state", default=Path("state.json"), type=Path)
    ap.add_argument("--image-out", default=Path("latest.jpg"), type=Path)
    ap.add_argument("--ffmpeg-input", default="1", help='ffmpeg avfoundation input (default: "1")')
    ap.add_argument("--ffmpeg-bin", default="ffmpeg")
    ap.add_argument("--poll-ms", type=int, default=200)
    ap.add_argument("--serial-timeout-ms", type=int, default=5000)
    ap.add_argument("--image-width", type=int, default=640, help="Captured image width in pixels")
    ap.add_argument("--jpeg-quality", type=int, default=8, help="ffmpeg MJPEG quality (2=best, 31=smallest)")
    ap.add_argument("--template", type=Path, help="Optional template image path for bot localization")
    ap.add_argument("--template-stride", type=int, default=4, help="Template search stride in downsampled pixels")
    ap.add_argument("--template-downsample", type=int, default=2, help="Template matching downsample factor")
    ap.add_argument("--capture-every-loop", action="store_true", help="Capture image every poll tick (not only after instruction)")
    ap.add_argument(
        "--clear-instructions-on-start",
        action="store_true",
        help="Truncate the instruction JSONL file at startup before processing",
    )

    args = ap.parse_args()

    if args.clear_instructions_on_start:
        args.instructions.parent.mkdir(parents=True, exist_ok=True)
        args.instructions.write_text("", encoding="utf-8")

    bridge = SerialBridge(args.port, args.baud, timeout_s=max(args.serial_timeout_ms / 1000.0, 0.1))
    line_cursor = 0

    try:
      while True:
        loop_ts = ts_now()
        did_work = False

        try:
            instructions, line_cursor = read_new_instructions(args.instructions, line_cursor)
        except Exception as e:
            err_obj = {
                "ts": loop_ts,
                "event": "instruction_read_error",
                "error": str(e),
            }
            append_jsonl(args.results, err_obj)
            write_state(args.state, err_obj)
            time.sleep(max(args.poll_ms / 1000.0, 0.02))
            continue

        for inst in instructions:
            did_work = True
            step = process_instruction(
                bridge,
                inst,
                serial_timeout_s=max(args.serial_timeout_ms / 1000.0, 0.1),
            )
            ok_img, img_msg = capture_image(
                args.image_out,
                args.ffmpeg_input,
                args.ffmpeg_bin,
                args.image_width,
                args.jpeg_quality,
            )
            step["image"] = {
                "ok": ok_img,
                "message": img_msg,
                "path": str(args.image_out),
            }
            if ok_img and args.template:
                step["detection"] = detect_template(
                    args.image_out,
                    args.template,
                    stride=args.template_stride,
                    downsample=args.template_downsample,
                )
            append_jsonl(args.results, step)
            write_state(args.state, step)

        if args.capture_every_loop and not did_work:
            ok_img, img_msg = capture_image(
                args.image_out,
                args.ffmpeg_input,
                args.ffmpeg_bin,
                args.image_width,
                args.jpeg_quality,
            )
            heartbeat = {
                "ts": loop_ts,
                "event": "heartbeat",
                "image": {
                    "ok": ok_img,
                    "message": img_msg,
                    "path": str(args.image_out),
                },
            }
            if ok_img and args.template:
                heartbeat["detection"] = detect_template(
                    args.image_out,
                    args.template,
                    stride=args.template_stride,
                    downsample=args.template_downsample,
                )
            append_jsonl(args.results, heartbeat)
            write_state(args.state, heartbeat)

        time.sleep(max(args.poll_ms / 1000.0, 0.02))

    except KeyboardInterrupt:
        return 0
    finally:
        bridge.close()


if __name__ == "__main__":
    sys.exit(main())
