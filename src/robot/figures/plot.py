"""Generate PNG figures for the Robot branch bonus from ``results/*.csv`` (pure numpy + zlib, no matplotlib required)."""
from __future__ import annotations

import csv
import struct
import zlib
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
RES_DIR = ROOT / "results"
FIG_DIR = Path(__file__).resolve().parent

# Minimal 5x7 bitmap font for crisp labels (digits, uppercase/lowercase ASCII, punctuation)
FONT_5X7 = {
    " ": ["00000", "00000", "00000", "00000", "00000", "00000", "00000"],
    ".": ["00000", "00000", "00000", "00000", "00000", "01100", "01100"],
    ",": ["00000", "00000", "00000", "00000", "01100", "01100", "01000"],
    ":": ["00000", "01100", "01100", "00000", "01100", "01100", "00000"],
    "-": ["00000", "00000", "00000", "11111", "00000", "00000", "00000"],
    "+": ["00000", "00100", "00100", "11111", "00100", "00100", "00000"],
    "/": ["00001", "00010", "00010", "00100", "01000", "01000", "10000"],
    "(": ["00010", "00100", "01000", "01000", "01000", "00100", "00010"],
    ")": ["01000", "00100", "00010", "00010", "00010", "00100", "01000"],
    "_": ["00000", "00000", "00000", "00000", "00000", "00000", "11111"],
    "=": ["00000", "00000", "11111", "00000", "11111", "00000", "00000"],
    "*": ["00000", "10101", "01110", "11111", "01110", "10101", "00000"],
    "0": ["01110", "10001", "10011", "10101", "11001", "10001", "01110"],
    "1": ["00100", "01100", "00100", "00100", "00100", "00100", "01110"],
    "2": ["01110", "10001", "00001", "00110", "01000", "10000", "11111"],
    "3": ["11110", "00001", "00001", "01110", "00001", "00001", "11110"],
    "4": ["00010", "00110", "01010", "10010", "11111", "00010", "00010"],
    "5": ["11111", "10000", "11110", "00001", "00001", "10001", "01110"],
    "6": ["00110", "01000", "10000", "11110", "10001", "10001", "01110"],
    "7": ["11111", "00001", "00010", "00100", "01000", "01000", "01000"],
    "8": ["01110", "10001", "10001", "01110", "10001", "10001", "01110"],
    "9": ["01110", "10001", "10001", "01111", "00001", "00010", "01100"],
    "A": ["01110", "10001", "10001", "11111", "10001", "10001", "10001"],
    "B": ["11110", "10001", "10001", "11110", "10001", "10001", "11110"],
    "C": ["01110", "10001", "10000", "10000", "10000", "10001", "01110"],
    "D": ["11100", "10010", "10001", "10001", "10001", "10010", "11100"],
    "E": ["11111", "10000", "10000", "11110", "10000", "10000", "11111"],
    "F": ["11111", "10000", "10000", "11110", "10000", "10000", "10000"],
    "G": ["01110", "10001", "10000", "10111", "10001", "10001", "01110"],
    "H": ["10001", "10001", "10001", "11111", "10001", "10001", "10001"],
    "I": ["01110", "00100", "00100", "00100", "00100", "00100", "01110"],
    "L": ["10000", "10000", "10000", "10000", "10000", "10000", "11111"],
    "M": ["10001", "11011", "10101", "10101", "10001", "10001", "10001"],
    "N": ["10001", "11001", "10101", "10011", "10001", "10001", "10001"],
    "O": ["01110", "10001", "10001", "10001", "10001", "10001", "01110"],
    "P": ["11110", "10001", "10001", "11110", "10000", "10000", "10000"],
    "R": ["11110", "10001", "10001", "11110", "10100", "10010", "10001"],
    "S": ["01111", "10000", "10000", "01110", "00001", "00001", "11110"],
    "T": ["11111", "00100", "00100", "00100", "00100", "00100", "00100"],
    "U": ["10001", "10001", "10001", "10001", "10001", "10001", "01110"],
    "V": ["10001", "10001", "10001", "10001", "10001", "01010", "00100"],
    "W": ["10001", "10001", "10001", "10101", "10101", "11011", "10001"],
    "X": ["10001", "10001", "01010", "00100", "01010", "10001", "10001"],
    "a": ["00000", "00000", "01110", "00001", "01111", "10001", "01111"],
    "b": ["10000", "10000", "11110", "10001", "10001", "10001", "11110"],
    "c": ["00000", "00000", "01110", "10000", "10000", "10001", "01110"],
    "d": ["00001", "00001", "01111", "10001", "10001", "10001", "01111"],
    "e": ["00000", "00000", "01110", "10001", "11111", "10000", "01110"],
    "f": ["00110", "01001", "01000", "11100", "01000", "01000", "01000"],
    "g": ["00000", "00000", "01111", "10001", "01111", "00001", "01110"],
    "h": ["10000", "10000", "11110", "10001", "10001", "10001", "10001"],
    "i": ["00100", "00000", "01100", "00100", "00100", "00100", "01110"],
    "k": ["10000", "10000", "10010", "10100", "11000", "10100", "10010"],
    "l": ["01100", "00100", "00100", "00100", "00100", "00100", "01110"],
    "m": ["00000", "00000", "11010", "10101", "10101", "10001", "10001"],
    "n": ["00000", "00000", "11110", "10001", "10001", "10001", "10001"],
    "o": ["00000", "00000", "01110", "10001", "10001", "10001", "01110"],
    "p": ["00000", "00000", "11110", "10001", "11110", "10000", "10000"],
    "r": ["00000", "00000", "10110", "11001", "10000", "10000", "10000"],
    "s": ["00000", "00000", "01111", "10000", "01110", "00001", "11110"],
    "t": ["01000", "01000", "11100", "01000", "01000", "01001", "00110"],
    "u": ["00000", "00000", "10001", "10001", "10001", "10011", "01101"],
    "v": ["00000", "00000", "10001", "10001", "10001", "01010", "00100"],
    "w": ["00000", "00000", "10001", "10001", "10101", "10101", "01010"],
    "x": ["00000", "00000", "10001", "01010", "00100", "01010", "10001"],
    "y": ["00000", "00000", "10001", "10001", "01111", "00001", "01110"],
}


def save_png(path: Path, img: np.ndarray) -> None:
    """Write an ``(H, W, 3)`` uint8 RGB array to a PNG file using zlib."""
    h, w, _ = img.shape
    raw = b"".join(b"\x00" + img[y].tobytes() for y in range(h))
    compressed = zlib.compress(raw, level=9)

    def chunk(tag: bytes, data: bytes) -> bytes:
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

    ihdr = struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0)
    png = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", compressed) + chunk(b"IEND", b"")
    path.write_bytes(png)


def draw_rect(img: np.ndarray, x0: int, y0: int, x1: int, y1: int, color: tuple[int, int, int]) -> None:
    h, w, _ = img.shape
    x0, x1 = max(0, x0), min(w, x1)
    y0, y1 = max(0, y0), min(h, y1)
    if x0 < x1 and y0 < y1:
        img[y0:y1, x0:x1] = color


def draw_box(img: np.ndarray, x0: int, y0: int, x1: int, y1: int, color: tuple[int, int, int], t: int = 1) -> None:
    draw_rect(img, x0, y0, x1, y0 + t, color)
    draw_rect(img, x0, y1 - t, x1, y1, color)
    draw_rect(img, x0, y0, x0 + t, y1, color)
    draw_rect(img, x1 - t, y0, x1, y1, color)


def draw_text(img: np.ndarray, x: int, y: int, text: str, color=(20, 25, 35), scale: int = 2, center: bool = False) -> None:
    if center:
        w = len(text) * 6 * scale - scale
        x = int(x - w // 2)
    cx = int(x)
    for ch in text:
        glyph = FONT_5X7.get(ch, FONT_5X7[" "])
        for row_idx, row in enumerate(glyph):
            for col_idx, bit in enumerate(row):
                if bit == "1":
                    draw_rect(img, cx + col_idx * scale, y + row_idx * scale,
                              cx + (col_idx + 1) * scale, y + (row_idx + 1) * scale, color)
        cx += 6 * scale


def color_map(frac: float) -> tuple[int, int, int]:
    """Interpolate red -> amber -> green for success rate in [0, 1]."""
    frac = max(0.0, min(1.0, frac))
    if frac < 0.5:
        t = frac / 0.5
        return (int(215 + 25 * t), int(65 + 125 * t), int(65 - 15 * t))
    t = (frac - 0.5) / 0.5
    return (int(240 - 190 * t), int(190 - 25 * t), int(50 + 50 * t))


def plot_phase_heatmap() -> Path:
    with open(RES_DIR / "phase.csv", newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))

    widths = sorted({float(r["width"]) for r in rows})
    lds = sorted({float(r["lookahead"]) for r in rows})

    def grid_counts(src: str) -> np.ndarray:
        mat = np.zeros((len(widths), len(lds)), dtype=int)
        for wi, w in enumerate(widths):
            for li, ld in enumerate(lds):
                sub = [r for r in rows if r["path_source"] == src and r["split"] == "tuning"
                       and abs(float(r["width"]) - w) < 1e-6 and abs(float(r["lookahead"]) - ld) < 1e-6]
                mat[wi, li] = sum(1 for r in sub if r["success"] == "True")
        return mat

    mat_center = grid_counts("centerline")
    mat_astar = grid_counts("astar")

    H, W = 520, 1080
    img = np.full((H, W, 3), 255, dtype=np.uint8)
    draw_text(img, W // 2, 20, "Experiment B: Successes / 5 (W vs look-ahead, v_ref = 0.6 m/s)", scale=2, center=True)

    cell_w, cell_h = 56, 48
    panels = [("Centerline Reference", mat_center, 95), ("A* Path (Bonus)", mat_astar, 575)]

    for title, mat, ox in panels:
        oy = 95
        draw_text(img, ox + (len(lds) * cell_w) // 2, 62, title, scale=2, center=True)
        for wi, w in enumerate(widths):
            y0 = oy + (len(widths) - 1 - wi) * cell_h
            draw_text(img, ox - 48, y0 + 17, f"{w:.1f}", scale=2)
            for li, ld in enumerate(lds):
                x0 = ox + li * cell_w
                val = int(mat[wi, li])
                col = color_map(val / 5.0)
                draw_rect(img, x0 + 2, y0 + 2, x0 + cell_w - 2, y0 + cell_h - 2, col)
                draw_box(img, x0 + 2, y0 + 2, x0 + cell_w - 2, y0 + cell_h - 2, (235, 238, 242), 1)
                txt_col = (255, 255, 255) if val in (0, 5) else (20, 25, 35)
                draw_text(img, x0 + cell_w // 2, y0 + 17, str(val), color=txt_col, scale=2, center=True)
        for li, ld in enumerate(lds):
            x0 = ox + li * cell_w + cell_w // 2
            draw_text(img, x0, oy + len(widths) * cell_h + 14, f"{ld:.1f}", scale=2, center=True)
        draw_text(img, ox + (len(lds) * cell_w) // 2, oy + len(widths) * cell_h + 44, "Look-ahead l_d (m)", scale=2, center=True)
        draw_text(img, ox - 75, oy + (len(widths) * cell_h) // 2 - 20, "W(m)", scale=2)

    # Legend bar
    lx = 360
    ly = 470
    draw_text(img, lx - 105, ly + 4, "Goals / 5:", scale=2)
    for k in range(6):
        bx = lx + k * 60
        draw_rect(img, bx, ly, bx + 48, ly + 22, color_map(k / 5.0))
        draw_box(img, bx, ly, bx + 48, ly + 22, (120, 125, 135), 1)
        txt_col = (255, 255, 255) if k in (0, 5) else (20, 25, 35)
        draw_text(img, bx + 24, ly + 4, str(k), color=txt_col, scale=2, center=True)

    out_path = FIG_DIR / "phase_heatmap.png"
    save_png(out_path, img)
    return out_path


def plot_matrix_summary() -> Path:
    with open(RES_DIR / "matrix.csv", newline="", encoding="utf-8") as f:
        m_rows = [r for r in csv.DictReader(f) if r["split"] == "tuning"]
    with open(RES_DIR / "noise.csv", newline="", encoding="utf-8") as f:
        n_rows = list(csv.DictReader(f))

    planners = ["astar", "astar_smooth", "rrtstar", "rrtstar_smooth"]
    lds = [0.3, 0.6, 1.0]
    ld_colors = [(46, 117, 182), (237, 125, 49), (112, 173, 71)]

    H, W = 480, 1080
    img = np.full((H, W, 3), 255, dtype=np.uint8)
    draw_text(img, W // 2, 20, "Experiment A (Planner x l_d) & LiDAR Noise Bonus (v_ref = 0.6 m/s)", scale=2, center=True)

    # Left panel: Matrix success / 5
    ox, oy = 90, 90
    pw, ph = 560, 270
    draw_box(img, ox, oy, ox + pw, oy + ph, (160, 165, 175), 1)
    draw_text(img, ox + pw // 2, 60, "Matrix: Goals / 5 on 5 Tuning Seeds", scale=2, center=True)
    for k in range(6):
        y = oy + ph - int(k * ph / 5)
        draw_rect(img, ox, y, ox + pw, y + 1, (230, 234, 238))
        draw_text(img, ox - 28, y - 7, str(k), scale=2)

    group_w = pw // len(planners)
    bar_w = 32
    for pi, p in enumerate(planners):
        gx = ox + pi * group_w + 22
        draw_text(img, ox + pi * group_w + group_w // 2, oy + ph + 14, p.replace("_smooth", "+sm"), scale=2, center=True)
        for li, ld in enumerate(lds):
            sub = [r for r in m_rows if r["planner"] == p and abs(float(r["lookahead"]) - ld) < 1e-6]
            succ = sum(1 for r in sub if r["success"] == "True")
            bh = int(succ * ph / 5)
            bx = gx + li * (bar_w + 6)
            by = oy + ph - bh
            draw_rect(img, bx, by, bx + bar_w, oy + ph, ld_colors[li])
            draw_text(img, bx + bar_w // 2, max(oy + 4, by - 18), str(succ), scale=2, center=True)

    # Legend for Left panel
    for li, ld in enumerate(lds):
        lx = ox + 80 + li * 150
        draw_rect(img, lx, oy + ph + 55, lx + 20, oy + ph + 70, ld_colors[li])
        draw_text(img, lx + 28, oy + ph + 55, f"ld={ld:.1f} m", scale=2)

    # Right panel: Noise sweep
    nx0, ny0 = 720, 90
    nw, nh = 300, 270
    draw_box(img, nx0, ny0, nx0 + nw, ny0 + nh, (160, 165, 175), 1)
    draw_text(img, nx0 + nw // 2, 60, "Bonus: LiDAR Replan (ld=0.6 m)", scale=2, center=True)
    for k in range(6):
        y = ny0 + nh - int(k * nh / 5)
        draw_rect(img, nx0, y, nx0 + nw, y + 1, (230, 234, 238))
        draw_text(img, nx0 - 28, y - 7, str(k), scale=2)

    noises = sorted({float(r["noise_std"]) for r in n_rows})
    for ni, ns in enumerate(noises):
        sub = [r for r in n_rows if abs(float(r["noise_std"]) - ns) < 1e-6]
        succ = sum(1 for r in sub if r["success"] == "True")
        bh = int(succ * nh / 5)
        bx = nx0 + 25 + ni * 68
        by = ny0 + nh - bh
        draw_rect(img, bx, by, bx + 40, ny0 + nh, (84, 130, 180))
        draw_text(img, bx + 20, max(ny0 + 4, by - 18), str(succ), scale=2, center=True)
        draw_text(img, bx + 20, ny0 + nh + 14, f"{ns:.2f}", scale=2, center=True)
    draw_text(img, nx0 + nw // 2, ny0 + nh + 55, "Range noise std (m)", scale=2, center=True)

    out_path = FIG_DIR / "matrix_summary.png"
    save_png(out_path, img)
    return out_path


def main() -> None:
    FIG_DIR.mkdir(parents=True, exist_ok=True)
    p1 = plot_phase_heatmap()
    p2 = plot_matrix_summary()
    for p in (p1, p2):
        kb = p.stat().st_size / 1024.0
        print(f"Wrote {p.name} ({kb:.1f} KB)")


if __name__ == "__main__":
    main()
