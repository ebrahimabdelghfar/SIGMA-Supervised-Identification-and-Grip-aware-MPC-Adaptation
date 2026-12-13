#!/usr/bin/env python3
"""Edits the cameras from vehicle_demo_capture.py into an annotated vehicle-dynamics video.

    python3 docs/scripts/vehicle_demo_compose.py --src ~/vehicle_demo --out docs/media/sigma_vehicle.mp4
"""
import argparse
import csv
import json
import math
import subprocess
from multiprocessing import Pool
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from demo_video_compose import (DIM, FPS, H, INK, M, MPC, MU_HAT, MUTED, PP, SS, W, panel, s, text, text_w)

WHEELS = ['FL', 'FR', 'RL', 'RR']
STATIC_LOAD_MAX = 2400.0
SLOW = 0.35
CALLOUT_HOLD = 4.0


class Ctx:
    """Holds the run's data in each worker process, filled by the pool initialiser."""
    tel = spec = src = plan = cuts = None


def init(tel, spec, src, plan, cuts):
    Ctx.tel, Ctx.spec, Ctx.src, Ctx.plan, Ctx.cuts = tel, spec, src, plan, cuts


def load(src):
    rows = list(csv.DictReader((src / 'telemetry.csv').open()))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


def first(mask):
    return int(np.argmax(mask)) if mask.any() else None


def sections(tel, spec):
    """Lists (camera, first frame, last frame, slow-motion windows, section, title, detail) in screen order."""
    tl, s_, t, v = spec['timeline'], tel['s'], tel['t'], tel['v']
    n = len(t)
    at = lambda metres: first(s_ >= metres)
    sweep0, sweep1 = first(t >= tl['sweep'][0]), first(t >= tl['sweep'][1])
    launch = first(t >= tl['launch'])
    bump_full, bump_left = at(tl['bump_full']), at(tl['bump_left'])
    slalom0, slalom1 = at(tl['slalom'][0]), at(tl['slalom'][1])
    stop0 = at(tl['stop_at'] - 20)
    halted = first((s_ >= tl['stop_at']) & (v < 0.3))
    relaunch = halted + first(v[halted:] > 1.0) if halted is not None else None
    win = lambda k: (k - int(0.5 / spec['dt']), k + int(1.6 / spec['dt']))
    out = [('free', sweep0 - 20, sweep1 + 10, [], 'STEERING', 'Full-lock steering sweep at standstill',
            f'±{spec["max_steer_deg"]:.0f}° commanded, measured at each front wheel'),
           ('wheel', launch + 40, bump_full + 70, [win(bump_full)], 'SUSPENSION', 'Full-width bump',
            f'At {v[bump_full] * 3.6:.0f} km/h the front-left wishbones swing as the upright rises'),
           ('side', bump_full + 70, bump_left + 75, [win(bump_left)], 'SUSPENSION', 'Left wheels only',
            'One side lifts: roll and diagonal load transfer'),
           ('side', slalom0, slalom1, [], 'LOAD TRANSFER', 'Slalom',
            f'At {np.median(v[slalom0:slalom1]) * 3.6:.0f} km/h the load swings between left and right wheels'),
           ('wheel', stop0, relaunch + 15, [], 'BRAKING', 'Hard stop',
            'The nose dives and the front suspension compresses under the load'),
           ('free', at(tl['limit_slalom'][0]) - 30, at(tl['limit_slalom'][1]) + 30, [], 'TIRE FORCES',
            'Slalom at the grip limit', 'Each dot is a tyre force against its friction circle')]
    return out


def build_plan(tel, spec, cuts):
    """Gives (camera, frame, section index, seconds into the section) for every output frame."""
    dt = spec['dt']
    plan = []
    for n, (cam, a, b, slow, *_rest) in enumerate(cuts):
        pos = float(a)
        while pos <= b:
            k = int(pos)
            plan.append((cam, k, n, (k - a) * dt))
            rate = SLOW if any(lo <= k <= hi for lo, hi in slow) else 1.0
            pos += rate / (FPS * dt)
    return plan


def wheel_diagram(d, box, i, mode):
    """Draws the car from above with each tyre's load as a bar, or its force inside a friction circle."""
    tel = Ctx.tel
    x0, y0, x1, y1 = box
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2 + 6
    d.rounded_rectangle(s(cx - 16, cy - 58, cx + 16, cy + 58), 12 * SS, outline=(255, 255, 255, 70), width=SS)
    d.polygon([c for p in ((cx, cy - 70), (cx - 8, cy - 58), (cx + 8, cy - 58)) for c in s(*p)],
              fill=(255, 255, 255, 70))
    spots = {'FL': (cx - 46, cy - 38), 'FR': (cx + 46, cy - 38), 'RL': (cx - 46, cy + 38), 'RR': (cx + 46, cy + 38)}
    for w, (wx, wy) in spots.items():
        load = tel[f'{w}_load'][i]
        steer = math.radians(tel['steer_fl_deg' if w == 'FL' else 'steer_fr_deg'][i]) if w in ('FL', 'FR') else 0.0
        corners = [(-7, -15), (7, -15), (7, 15), (-7, 15)]
        rot = [(wx + px * math.cos(steer) - py * math.sin(steer), wy + px * math.sin(steer) + py * math.cos(steer))
               for px, py in corners]
        d.polygon([c for p in rot for c in s(*p)], fill=(236, 240, 245, 200))
        side = -1 if w in ('FL', 'RL') else 1
        if mode == 'load':
            frac = min(load / STATIC_LOAD_MAX, 1.0)
            bx = wx + side * 26
            d.rounded_rectangle(s(bx - 4, wy - 26, bx + 4, wy + 26), 3 * SS, fill=(255, 255, 255, 30))
            colour = PP if load > 1.6 * STATIC_LOAD_MAX / 4 else MPC
            d.rounded_rectangle(s(bx - 4, wy + 26 - 52 * frac, bx + 4, wy + 26), 3 * SS, fill=colour)
            text(d, (bx + side * 12, wy), f'{load:4.0f} N', 'mono', MUTED, 'lm' if side > 0 else 'rm')
        else:
            grip = max(tel[f'{w}_mu'][i] * load, 1.0)
            fx, fy = tel[f'{w}_long'][i] / grip, tel[f'{w}_lat'][i] / grip
            ox = wx + side * 46
            r = 20
            d.ellipse(s(ox - r, wy - r, ox + r, wy + r), outline=(255, 255, 255, 90), width=SS)
            d.line(s(ox - r, wy, ox + r, wy), fill=(255, 255, 255, 30), width=1)
            d.line(s(ox, wy - r, ox, wy + r), fill=(255, 255, 255, 30), width=1)
            u = min(math.hypot(fx, fy), 1.0)
            scale = u / max(math.hypot(fx, fy), 1e-6)
            px, py = ox + fy * scale * r, wy - fx * scale * r
            d.line(s(ox, wy, px, py), fill=MU_HAT + (200,), width=2 * SS)
            d.ellipse(s(px - 4, py - 4, px + 4, py + 4), fill=PP if u > 0.9 else MU_HAT)


def render(k):
    cam, i, sec, into = Ctx.plan[k]
    tel, spec = Ctx.tel, Ctx.spec
    _, _, _, _, label, title, detail = Ctx.cuts[sec]
    base = Image.open(Ctx.src / cam / f'{i:06d}.jpg').convert('RGB')
    bg = Image.new('RGBA', (W * SS, H * SS), (0, 0, 0, 0))
    ov = Image.new('RGBA', bg.size, (0, 0, 0, 0))
    d = ImageDraw.Draw(ov)

    sub = 'Vehicle model in CARLA'
    bw = max(text_w(sub, 'sub'), text_w('SIGMA', 'brand')) + 36
    panel(base, bg, (M, M, int(M + bw), M + 62))
    text(d, (M + 18, M + 13), 'SIGMA', 'brand', INK)
    text(d, (M + 18, M + 40), sub, 'sub', MUTED)

    cw = text_w(label, 'chip') + 24
    panel(base, bg, (int(W - M - cw - 28), M, W - M, M + 62))
    text(d, (W - M - cw - 14, M + 11), 'SECTION', 'label', DIM)
    d.rounded_rectangle(s(W - M - cw - 14, M + 27, W - M - 14, M + 49), 11 * SS, fill=MPC)
    text(d, (W - M - 14 - cw / 2, M + 38), label, 'chip', (10, 13, 18), 'mm')
    slow = k > 0 and Ctx.plan[k - 1][1] == i or (k + 1 < len(Ctx.plan) and Ctx.plan[k + 1][1] == i)
    clock = f't {tel["t"][i]:5.1f} s   {"slow motion" if slow else "real time"}'
    text(d, (W - M - 3, M + 77), clock, 'mono', (0, 0, 0, 160), 'ra')
    text(d, (W - M - 4, M + 76), clock, 'mono', (236, 240, 245, 230), 'ra')

    # Speed and steering cluster
    bx, by = M, H - M - 152
    panel(base, bg, (bx, by, bx + 300, H - M))
    text(d, (bx + 18, by + 16), 'SPEED', 'label', DIM)
    kmh = f'{tel["v"][i] * 3.6:.0f}'
    text(d, (bx + 16, by + 64), kmh, 'big', INK, 'ls')
    text(d, (bx + 18 + text_w(kmh, 'big'), by + 64), 'km/h', 'unit', MUTED, 'ls')
    text(d, (bx + 282, by + 64), f'{tel["ax"][i] / 9.81:+.2f} g long', 'mono', MUTED, 'rs')
    text(d, (bx + 18, by + 88), 'FRONT WHEEL ANGLE', 'label', DIM)
    text(d, (bx + 282, by + 88), f'L {tel["steer_fl_deg"][i]:+5.1f}°  R {tel["steer_fr_deg"][i]:+5.1f}°',
         'mono', MUTED, 'ra')
    frac = tel['steer_fl_deg'][i] / spec['max_steer_deg']
    d.rounded_rectangle(s(bx + 18, by + 106, bx + 282, by + 112), 3 * SS, fill=(255, 255, 255, 30))
    mid = bx + 150
    a_, b_ = sorted((mid, mid + frac * 132))
    d.rounded_rectangle(s(a_, by + 106, max(b_, a_ + 2), by + 112), 3 * SS, fill=MPC)
    text(d, (bx + 18, by + 122), 'ROLL / PITCH', 'label', DIM)
    text(d, (bx + 282, by + 122), f'{tel["roll_deg"][i]:+5.1f}° / {tel["pitch_deg"][i]:+5.1f}°  '
         f'{tel["ay"][i] / 9.81:+.2f} g lat', 'mono', MUTED, 'ra')

    # Wheel diagram
    dw, dh = 300, 220
    dx0, dy0 = W - M - dw, H - M - dh
    panel(base, bg, (dx0, dy0, W - M, H - M))
    mode = 'force' if label == 'TIRE FORCES' else 'load'
    text(d, (dx0 + 18, dy0 + 14), 'TYRE FORCE / FRICTION CIRCLE' if mode == 'force' else 'WHEEL LOADS', 'label', DIM)
    wheel_diagram(d, (dx0, dy0 + 20, W - M, H - M), i, mode)

    # Spec sheet while the car stands
    if label == 'STEERING':
        rows = [('Mass', f'{spec["mass_kg"]:.0f} kg'), ('Drive', spec['drive_mode']),
                ('Wheelbase', f'{spec["wheelbase_m"]:.2f} m'), ('Track', f'{spec["track_m"]:.2f} m'),
                ('Max steer', f'{spec["max_steer_deg"]:.0f}°'), ('Wheel radius', f'{spec["wheel_radius_cm"]:.1f} cm'),
                ('Motor torque', f'{spec["peak_motor_torque_nm"]:.1f} N·m'),
                ('Final drive', f'{spec["final_ratio"]:.1f} : 1'),
                ('Brake torque', f'{spec["brake_torque_front_nm"]:.0f} / {spec["brake_torque_rear_nm"]:.0f} N·m'),
                ('Drag coefficient', f'{spec["drag_coefficient"]:.2f}')]
        a = min(1.0, into / 0.6)
        sx0, sy0 = M, M + 80
        panel(base, bg, (sx0, sy0, sx0 + 300, sy0 + 40 + 24 * len(rows)))
        text(d, (sx0 + 18, sy0 + 12), 'THE CAR', 'label', DIM)
        for n, (key, val) in enumerate(rows):
            y = sy0 + 34 + 24 * n
            text(d, (sx0 + 18, y), key, 'detail', (150, 160, 174, int(255 * a)))
            text(d, (sx0 + 282, y), val, 'mono', (236, 240, 245, int(255 * a)), 'ra')

    # Section callout
    if into <= CALLOUT_HOLD:
        fade = min(1.0, into / 0.4, (CALLOUT_HOLD - into) / 0.4)
        alpha = int(255 * max(0.0, fade))
        tw = max(text_w(title, 'toast'), text_w(detail, 'detail')) + 44
        tx0 = (bx + 300 + dx0) / 2 - tw / 2
        ty0 = H - M - 66
        layer = Image.new('RGBA', ov.size, (0, 0, 0, 0))
        toast = Image.new('RGBA', ov.size, (0, 0, 0, 0))
        ld = ImageDraw.Draw(layer)
        panel(base, toast, (int(tx0), ty0, int(tx0 + tw), H - M))
        ld.rounded_rectangle(s(tx0 + 14, ty0 + 15, tx0 + 18, H - M - 15), 2 * SS, fill=MPC)
        text(ld, (tx0 + 30, ty0 + 14), title, 'toast', INK)
        text(ld, (tx0 + 30, ty0 + 38), detail, 'detail', MUTED)
        toast.alpha_composite(layer)
        toast.putalpha(toast.getchannel('A').point(lambda a_: a_ * alpha // 255))
        ov.alpha_composite(toast)

    bg.alpha_composite(ov)
    base = base.convert('RGBA')
    base.alpha_composite(bg.resize((W, H), Image.LANCZOS))
    return base.convert('RGB').tobytes()


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--src', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--jobs', type=int, default=3, help='render processes, to bound power draw')
    parser.add_argument('--crf', type=int, default=27)
    parser.add_argument('--still', type=int, default=None, help='write one output frame as PNG and stop')
    args = parser.parse_args()

    spec = json.loads((args.src / 'meta.json').read_text())
    tel = load(args.src)
    cuts = sections(tel, spec)
    plan = build_plan(tel, spec, cuts)
    init_args = (tel, spec, args.src, plan, cuts)
    if args.still is not None:
        init(*init_args)
        Image.frombytes('RGB', (W, H), render(args.still)).save(args.out)
        return
    args.out.parent.mkdir(parents=True, exist_ok=True)
    ffmpeg = subprocess.Popen(
        ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{W}x{H}',
         '-r', str(FPS), '-i', '-', '-c:v', 'libx264', '-preset', 'slow', '-crf', str(args.crf),
         '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(args.out)], stdin=subprocess.PIPE)
    with Pool(args.jobs, initializer=init, initargs=init_args) as pool:
        for n, frame in enumerate(pool.imap(render, range(len(plan)), chunksize=8)):
            ffmpeg.stdin.write(frame)
            if n % 150 == 0:
                print(f'\r{n}/{len(plan)} frames', end='', flush=True)
    ffmpeg.stdin.close()
    ffmpeg.wait()
    print(f'\n{args.out}: {len(plan) / FPS:.0f} s')


if __name__ == '__main__':
    main()
