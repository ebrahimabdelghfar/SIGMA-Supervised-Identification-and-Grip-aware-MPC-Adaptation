"""Builds the cover's gold artwork: the faculty seal and the lab logo recoloured to gold, and the raceline outline.

Outputs (next to this file): asu_seal_gold.png, arl_gold.png, raceline_outline.tex.
"""
from pathlib import Path

import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
GOLD = np.array([212, 175, 55], dtype=float)
GOLD_LIGHT = np.array([240, 214, 128], dtype=float)


def gold_from_ink(rgba, ink):
    """Returns a gold RGBA image whose alpha is `ink` (0..1) and whose shade lightens towards the top."""
    h, w = ink.shape
    shade = np.linspace(1.0, 0.0, h)[:, None, None]
    rgb = GOLD + (GOLD_LIGHT - GOLD) * shade * 0.6
    out = np.zeros((h, w, 4), dtype=np.uint8)
    out[..., :3] = np.broadcast_to(rgb, (h, w, 3)).astype(np.uint8)
    out[..., 3] = (np.clip(ink, 0, 1) * 255).astype(np.uint8)
    return Image.fromarray(out, "RGBA")


def seal():
    im = np.asarray(Image.open(HERE.parent / "Pictures" / "asu_logo.jpg").convert("RGB"), dtype=float) / 255
    # The seal is blue ink on white: ink strength is how far a pixel is from white.
    ink = 1.0 - im.min(axis=2)
    ink = np.clip((ink - 0.08) / 0.6, 0, 1)
    gold_from_ink(None, ink).save(HERE / "asu_seal_gold.png")


def arl():
    im = np.asarray(Image.open(HERE / "ARL.png").convert("RGBA"), dtype=float) / 255
    ink = im[..., 3] * np.clip((1.0 - im[..., :3].min(axis=2) - 0.05) / 0.5, 0, 1)
    scale = 4
    img = gold_from_ink(None, ink)
    img.resize((img.width * scale, img.height * scale), Image.LANCZOS).save(HERE / "arl_gold.png")


def raceline():
    data = np.genfromtxt(ROOT / "data" / "traj_race_cl.csv", delimiter=";", comments="#")
    xy = data[:, 1:3]
    xy = xy[:: max(1, len(xy) // 400)]
    xy = xy - xy.mean(axis=0)
    xy = xy / np.abs(xy).max()
    pts = " -- ".join(f"({x:.4f},{y:.4f})" for x, y in xy)
    (HERE / "raceline_outline.tex").write_text(f"\\draw[racestyle] {pts} -- cycle;\n")


if __name__ == "__main__":
    seal()
    arl()
    raceline()
