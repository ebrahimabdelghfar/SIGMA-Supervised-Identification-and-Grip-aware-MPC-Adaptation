#!/usr/bin/env python3
"""Draws the annotated overlay on frames from demo_video_capture.py and encodes the README video.

Time-lapses the steady driving and drops to real time around every controller event. Writes an
MP4 and, with --clip, a short animated WebP that GitHub plays inline in the README.

    python3 docs/scripts/demo_video_compose.py --src ~/sigma_demo --out docs/media/sigma_demo.mp4 \\
        --begin 3 --end 375 --clip docs/media/sigma_demo.webp
"""
import argparse
import csv
import json
import math
import subprocess
from multiprocessing import Pool
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

W, H, M = 1280, 720, 24
SS = 2
FPS = 30
FONT_DIR = Path.home() / '.local/share/fonts/sigma'

INK = (236, 240, 245)
MUTED = (150, 160, 174)
DIM = (118, 128, 142)
PANEL = (8, 11, 16, 196)
EDGE = (255, 255, 255, 26)
PP = (245, 181, 68)
SWITCH = (236, 240, 245)
MPC = (53, 208, 165)
MU_HAT = (79, 179, 255)

STEPS = [('BOOTSTRAP', ('BOOTSTRAP_PP',)), ('PURE PURSUIT', ('RUNNING_PP',)),
         ('HAND-OVER', ('SWITCHING_TO_MPC', 'SWITCHING_TO_PP')), ('LTV-MPC', ('RUNNING_MPC',))]
STATE_COLOUR = {'BOOTSTRAP_PP': PP, 'RUNNING_PP': PP, 'SWITCHING_TO_MPC': SWITCH,
                'SWITCHING_TO_PP': SWITCH, 'RUNNING_MPC': MPC}
EVENTS = {
    'BOOTSTRAP_PP': ('Pure pursuit starts the car',
                     'The MPC waits until a tire model has been identified'),
    'RUNNING_PP': ('On-Track-SysID is learning the tires',
                   'Pacejka B, C, D, E per axle, fitted while the car drives'),
    'SWITCHING_TO_MPC': ('Hand-over to the LTV-MPC',
                         'Identified tires acknowledged and all six arming gates pass'),
    'RUNNING_MPC': ('Grip-aware LTV-MPC in control',
                    'The reference speed follows the identified friction'),
    'SWITCHING_TO_PP': ('Fallback to pure pursuit', 'The MPC failed its health check'),
    'MU_ONLINE': ('Fast friction estimate online', 'Fiala brush fit, about one update per second'),
}
EVENT_HOLD = 5.0
CHART_WINDOW = 45.0


def font(name, size):
    return ImageFont.truetype(str(FONT_DIR / name), size * SS)


F = {}


def fonts():
    if not F:
        F.update(brand=font('Inter-Bold.ttf', 22), sub=font('Inter-Medium.ttf', 12),
                 chip=font('Inter-SemiBold.ttf', 11), label=font('Inter-SemiBold.ttf', 10),
                 big=font('JetBrainsMono-Bold.ttf', 46), unit=font('Inter-Medium.ttf', 13),
                 mono=font('JetBrainsMono-Medium.ttf', 12), toast=font('Inter-SemiBold.ttf', 16),
                 detail=font('Inter-Regular.ttf', 13))
    return F


def num(row, key):
    try:
        return float(row[key])
    except (TypeError, ValueError):
        return math.nan


def load(src):
    rows = list(csv.DictReader((src / 'telemetry.csv').open()))
    tel = {k: np.array([num(r, k) for r in rows]) for k in
           ('sim_t', 'x', 'y', 'v', 'v_cmd', 'steer', 'e_y', 'solve_ms', 'mu_hat', 'sigma_mu',
            'mu_valid', 'mu_plant')}
    tel['state'] = [r['state'] or 'BOOTSTRAP_PP' for r in rows]
    events, last = [], None
    for t, s in zip(tel['sim_t'], tel['state']):
        if s != last:
            events.append((t, s))
            last = s
    valid = np.flatnonzero(tel['mu_valid'] == 1)
    if valid.size:
        events.append((tel['sim_t'][valid[0]], 'MU_ONLINE'))
    titles = dict(EVENTS)
    for n, (t, lap_s) in enumerate(laps(tel), start=1):
        events.append((t, f'LAP_{n}'))
        titles[f'LAP_{n}'] = (f'Lap {n} complete', f'{lap_s:.1f} s of simulated time')
    events.sort()
    return tel, events, titles


def laps(tel):
    """Lists (time, lap duration) at each return to the start point, timing the first lap from the first move."""
    d = np.hypot(tel['x'] - tel['x'][0], tel['y'] - tel['y'][0])
    out, away = [], False
    start = tel['sim_t'][np.argmax(d > 1.0)]
    for t, dist in zip(tel['sim_t'], d):
        if dist > 100.0:
            away = True
        elif away and dist < 8.0:
            out.append((t, t - start))
            start, away = t, False
    return out


def align(tel, poses):
    """Gives each rendered frame its telemetry time by matching the replayed ego pose to the logged one."""
    xy = np.column_stack((tel['x'], tel['y']))
    out, prev = np.empty(len(poses)), -1
    for k, p in enumerate(poses):
        lo, hi = max(prev - 15, 0), min(prev + 60, len(xy) - 1)
        j = np.arange(lo, hi + 1)
        # While the car stands still every pose matches, so the penalty advances one row per frame
        cost = ((xy[j] - p) ** 2).sum(axis=1) + 0.01 * (j - (prev + 1)) ** 2
        prev = int(j[np.argmin(cost)])
        out[k] = tel['sim_t'][prev]
    return out


def schedule(frame_t, dt, events, fast, begin, end):
    """Lists the source frame shown at every output frame, slowing to real time near events."""
    out, pos = [], float(np.searchsorted(frame_t, begin))
    while pos < len(frame_t) and frame_t[int(pos)] < end:
        k = int(pos)
        out.append(k)
        near = any(-2.0 <= frame_t[k] - te <= EVENT_HOLD + 1.0 for te, _ in events)
        pos += (1.0 if near else fast) / FPS / dt
    return out


class Ctx:
    """Holds the run's data in each worker process, filled by the pool initialiser."""
    tel = events = titles = frames = frame_t = None
    dt = 0.0
    sched = []
    fast = 1.0
    track = None


def init(tel, events, titles, frames, frame_t, dt, sched, fast):
    Ctx.tel, Ctx.events, Ctx.titles, Ctx.frames, Ctx.frame_t, Ctx.dt = tel, events, titles, frames, frame_t, dt
    Ctx.sched, Ctx.fast = sched, fast
    xs, ys = tel['x'], tel['y']
    Ctx.track = (np.nanmin(xs), np.nanmax(xs), np.nanmin(ys), np.nanmax(ys))


def s(*v):
    return [int(round(x * SS)) for x in v]


def panel(base, layer, box, radius=14):
    x0, y0, x1, y1 = box
    mask = Image.new('L', (x1 - x0, y1 - y0), 0)
    ImageDraw.Draw(mask).rounded_rectangle((0, 0, x1 - x0 - 1, y1 - y0 - 1), radius, fill=255)
    blurred = base.crop(box).filter(ImageFilter.GaussianBlur(12))
    base.paste(blurred, box[:2], mask)
    ImageDraw.Draw(layer).rounded_rectangle(s(*box), radius * SS, fill=PANEL, outline=EDGE, width=SS)


def text(d, xy, string, f, fill, anchor='la'):
    d.text(s(*xy), string, font=fonts()[f], fill=fill, anchor=anchor)


def text_w(string, f):
    return fonts()[f].getlength(string) / SS


def bar(d, x, y, w, frac, colour, centred=False):
    d.rounded_rectangle(s(x, y, x + w, y + 6), 3 * SS, fill=(255, 255, 255, 30))
    if math.isnan(frac):
        return
    frac = max(-1.0, min(1.0, frac)) if centred else max(0.0, min(1.0, frac))
    if centred:
        mid = x + w / 2
        a, b = sorted((mid, mid + frac * w / 2))
        d.rounded_rectangle(s(a, y, max(b, a + 2), y + 6), 3 * SS, fill=colour)
        d.line(s(mid, y - 3, mid, y + 9), fill=(255, 255, 255, 90), width=SS)
    else:
        d.rounded_rectangle(s(x, y, x + max(frac * w, 6), y + 6), 3 * SS, fill=colour)


def at(i):
    return int(min(np.searchsorted(Ctx.tel['sim_t'], i), len(Ctx.tel['sim_t']) - 1))


def chart(d, box, t_now, key, lo, hi, colour_of, band=None, ref=None, zero=False):
    x0, y0, x1, y1 = box
    tel = Ctx.tel
    a, b = at(t_now - CHART_WINDOW), at(t_now)
    idx = np.arange(a, b + 1, max(1, (b - a) // 180))

    def px(t, v):
        return (x0 + (t - (t_now - CHART_WINDOW)) / CHART_WINDOW * (x1 - x0),
                y1 - (min(max(v, lo), hi) - lo) / (hi - lo) * (y1 - y0))

    for frac in (0.0, 0.5, 1.0):
        yy = y0 + frac * (y1 - y0)
        d.line(s(x0, yy, x1, yy), fill=(255, 255, 255, 70 if zero and frac == 0.5 else 28), width=1)
    if band is not None:
        pts_hi, pts_lo = [], []
        for i in idx:
            m, sg = tel[key][i], tel[band][i]
            if not (math.isnan(m) or math.isnan(sg)):
                pts_hi.append(px(tel['sim_t'][i], m + sg))
                pts_lo.append(px(tel['sim_t'][i], m - sg))
        if len(pts_hi) > 1:
            d.polygon([c for p in pts_hi + pts_lo[::-1] for c in s(*p)], fill=MU_HAT + (50,))
    for series, colour, width in ((ref, (236, 240, 245, 170), 1.5), (key, None, 2.2)):
        if series is None:
            continue
        run, run_colour = [], None
        for i in idx:
            v = tel[series][i]
            c = colour or colour_of(i)
            if math.isnan(v) or c != run_colour:
                if len(run) > 1:
                    d.line([q for p in run for q in s(*p)], fill=run_colour, width=int(width * SS), joint='curve')
                run = run[-1:] if not math.isnan(v) and run else []
                run_colour = c
            if not math.isnan(v):
                run.append(px(tel['sim_t'][i], v))
        if len(run) > 1:
            d.line([q for p in run for q in s(*p)], fill=run_colour, width=int(width * SS), joint='curve')


def render(k):
    tel, src = Ctx.tel, Ctx.sched[k]
    t = Ctx.frame_t[src]
    i = at(t)
    state = tel['state'][i]
    colour = STATE_COLOUR.get(state, INK)
    base = Image.open(Ctx.frames / f'{src:06d}.jpg').convert('RGB')
    # Panel fills sit on their own layer because ImageDraw replaces alpha rather than blending it
    bg = Image.new('RGBA', (W * SS, H * SS), (0, 0, 0, 0))
    ov = Image.new('RGBA', bg.size, (0, 0, 0, 0))
    d = ImageDraw.Draw(ov)

    # Title block
    sub = 'Grip-aware MPC with online tire identification'
    bw = max(text_w(sub, 'sub'), text_w('SIGMA', 'brand')) + 36
    panel(base, bg, (M, M, int(M + bw), M + 62))
    text(d, (M + 18, M + 13), 'SIGMA', 'brand', INK)
    text(d, (M + 18, M + 40), sub, 'sub', MUTED)

    # Controller state machine
    active = next(n for n, (_, states) in enumerate(STEPS) if state in states or n == len(STEPS) - 1)
    chips = [(name, text_w(name, 'chip') + 24) for name, _ in STEPS]
    width = sum(w for _, w in chips) + 8 * (len(chips) - 1) + 28
    x = W - M - width
    panel(base, bg, (int(x), M, W - M, M + 62))
    text(d, (x + 14, M + 11), 'CONTROLLER', 'label', DIM)
    cx = x + 14
    for n, (name, w) in enumerate(chips):
        box = (cx, M + 27, cx + w, M + 49)
        if n == active:
            d.rounded_rectangle(s(*box), 11 * SS, fill=colour)
            text(d, (cx + w / 2, M + 38), name, 'chip', (10, 13, 18), 'mm')
        else:
            d.rounded_rectangle(s(*box), 11 * SS, outline=(255, 255, 255, 40 if n > active else 70), width=SS)
            text(d, (cx + w / 2, M + 38), name, 'chip', MUTED if n < active else DIM, 'mm')
        cx += w + 8
    speed = 1.0 if k == 0 else (src - Ctx.sched[k - 1]) * Ctx.dt * FPS
    lap = 1 + sum(1 for te, ev in Ctx.events if ev.startswith('LAP') and te <= t)
    total = sum(1 for _, ev in Ctx.events if ev.startswith('LAP'))
    lap_text = f'lap {min(lap, total)}/{total}   ' if total else ''
    clock = f'{lap_text}t {t:5.1f} s   {"real time" if speed < 1.5 else f"{speed:.0f}x time-lapse"}'
    text(d, (W - M - 4, M + 76), clock, 'mono', (236, 240, 245, 200), 'ra')

    # Speed, steering, solver cluster
    bx, by = M, H - M - 152
    panel(base, bg, (bx, by, bx + 300, H - M))
    v = tel['v'][i]
    text(d, (bx + 18, by + 16), 'SPEED', 'label', DIM)
    kmh = f'{v * 3.6:.0f}' if not math.isnan(v) else '-'
    text(d, (bx + 16, by + 64), kmh, 'big', INK, 'ls')
    text(d, (bx + 18 + text_w(kmh, 'big'), by + 64), 'km/h', 'unit', MUTED, 'ls')
    vc = tel['v_cmd'][i]
    if not math.isnan(vc):
        text(d, (bx + 282, by + 64), f'ref {vc * 3.6:3.0f}', 'mono', MUTED, 'rs')
    steer = tel['steer'][i]
    steer_max = np.nanmax(np.abs(tel['steer'])) or 1.0
    text(d, (bx + 18, by + 88), 'STEERING', 'label', DIM)
    text(d, (bx + 282, by + 88), '-' if math.isnan(steer) else f'{math.degrees(steer):+5.1f} deg',
         'mono', MUTED, 'ra')
    bar(d, bx + 18, by + 106, 264, -steer / steer_max, colour, centred=True)
    solve = tel['solve_ms'][i]
    text(d, (bx + 18, by + 120), 'MPC SOLVE / 50 ms PERIOD', 'label', DIM)
    text(d, (bx + 282, by + 120), '-' if math.isnan(solve) else f'{solve:4.1f} ms', 'mono', MUTED, 'ra')
    bar(d, bx + 18, by + 138, 264, solve / 50.0, MPC)

    # Friction and tracking charts
    cw, ch = 430, 206
    px0, py0 = W - M - cw, H - M - ch
    panel(base, bg, (px0, py0, W - M, H - M))
    text(d, (px0 + 18, py0 + 14), 'FRICTION', 'label', DIM)
    lx = W - M - 18
    for label, c in (('identified ±σ', MU_HAT), ('plant', INK)):
        lx -= text_w(label, 'label')
        text(d, (lx, py0 + 14), label, 'label', MUTED)
        d.line(s(lx - 18, py0 + 20, lx - 6, py0 + 20), fill=c, width=2 * SS)
        lx -= 30
    mu_now, mu_p = tel['mu_hat'][i], tel['mu_plant'][i]
    readout = f'μ̂ {mu_now:.2f}' if not math.isnan(mu_now) else 'μ̂ -'
    if not math.isnan(mu_p):
        readout += f'   μ {mu_p:.2f}'
    text(d, (px0 + 18, py0 + 30), readout, 'mono', INK)
    chart(d, (px0 + 18, py0 + 50, W - M - 18, py0 + 104), t, 'mu_hat', 0.3, 0.8,
          lambda _: MU_HAT, band='sigma_mu', ref='mu_plant')
    e_y = tel['e_y'][i]
    text(d, (px0 + 18, py0 + 118), 'LATERAL ERROR', 'label', DIM)
    text(d, (W - M - 18, py0 + 118), f'{e_y:+.2f} m' if not math.isnan(e_y) else '-', 'mono', MUTED, 'ra')
    chart(d, (px0 + 18, py0 + 136, W - M - 18, py0 + 190), t, 'e_y', -0.6, 0.6,
          lambda j: STATE_COLOUR.get(tel['state'][j], INK), zero=True)

    # Track map
    mw, mh = 200, 150
    mx0, my0 = W - M - mw, py0 - 12 - mh
    panel(base, bg, (mx0, my0, W - M, py0 - 12))
    xmin, xmax, ymin, ymax = Ctx.track
    scale = min((mw - 32) / (xmax - xmin), (mh - 32) / (ymax - ymin))
    ox = mx0 + (mw - (xmax - xmin) * scale) / 2
    oy = my0 + (mh + (ymax - ymin) * scale) / 2

    def mp(xv, yv):
        return (ox + (xv - xmin) * scale, oy - (yv - ymin) * scale)

    step = max(1, len(tel['x']) // 1500)
    pts = [q for j in range(0, len(tel['x']), step) for q in s(*mp(tel['x'][j], tel['y'][j]))]
    d.line(pts, fill=(255, 255, 255, 110), width=3 * SS, joint='curve')
    trail = range(at(t - 12.0), i + 1, 3)
    if len(trail) > 1:
        d.line([q for j in trail for q in s(*mp(tel['x'][j], tel['y'][j]))], fill=colour,
               width=3 * SS, joint='curve')
    cx, cy = mp(tel['x'][i], tel['y'][i])
    d.ellipse(s(cx - 5, cy - 5, cx + 5, cy + 5), fill=colour, outline=(10, 13, 18), width=2 * SS)

    # Event callout
    current = [(te, ev) for te, ev in Ctx.events if 0.0 <= t - te <= EVENT_HOLD]
    if current:
        te, ev = current[-1]
        title, detail = Ctx.titles[ev]
        fade = min(1.0, (t - te) / 0.4, (EVENT_HOLD - (t - te)) / 0.4)
        alpha = int(255 * max(0.0, fade))
        tw = max(text_w(title, 'toast'), text_w(detail, 'detail')) + 44
        tx0 = (bx + 300 + px0) / 2 - tw / 2
        ty0 = H - M - 66
        accent = MU_HAT if ev == 'MU_ONLINE' else STATE_COLOUR.get(ev, MPC if ev.startswith('LAP') else INK)
        layer = Image.new('RGBA', ov.size, (0, 0, 0, 0))
        toast = Image.new('RGBA', ov.size, (0, 0, 0, 0))
        ld = ImageDraw.Draw(layer)
        panel(base, toast, (int(tx0), ty0, int(tx0 + tw), H - M))
        ld.rounded_rectangle(s(tx0 + 14, ty0 + 15, tx0 + 18, H - M - 15), 2 * SS, fill=accent)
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
    parser.add_argument('--fast', type=float, default=4.0, help='time-lapse factor away from events')
    parser.add_argument('--clip', type=Path, help='also write a short animated WebP for the README')
    parser.add_argument('--clip-start', type=float, default=None,
                        help='clip start in output seconds, 3 s before the hand-over by default')
    parser.add_argument('--clip-length', type=float, default=18.0)
    parser.add_argument('--begin', type=float, default=0.0,
                        help='start at this many seconds into the run, after the spawn drop')
    parser.add_argument('--end', type=float, default=math.inf, help='stop at this many seconds into the run')
    parser.add_argument('--jobs', type=int, default=3, help='render processes, to bound power draw')
    parser.add_argument('--limit', type=int, default=0, help='render only this many output frames')
    parser.add_argument('--still', type=int, default=None, help='write one output frame as PNG and stop')
    args = parser.parse_args()

    meta = json.loads((args.src / 'frames.json').read_text())
    tel, events, titles = load(args.src)
    poses = np.loadtxt(args.src / 'frames.csv', delimiter=',', skiprows=1, usecols=(1, 2), ndmin=2)
    frame_t = align(tel, poses)
    # An event before the cut is shown from the first frame so its callout is not clipped
    events = [(max(t, args.begin), e) for t, e in events if t < args.end]
    sched = schedule(frame_t, meta['dt'], events, args.fast, args.begin, args.end)
    if args.limit:
        sched = sched[:args.limit]
    init_args = (tel, events, titles, args.src / 'frames', frame_t, meta['dt'], sched, args.fast)
    if args.still is not None:
        init(*init_args)
        Image.frombytes('RGB', (W, H), render(args.still)).save(args.out)
        return

    args.out.parent.mkdir(parents=True, exist_ok=True)
    ffmpeg = subprocess.Popen(
        ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{W}x{H}',
         '-r', str(FPS), '-i', '-', '-c:v', 'libx264', '-preset', 'slow', '-crf', '23',
         '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(args.out)], stdin=subprocess.PIPE)
    with Pool(args.jobs, initializer=init, initargs=init_args) as pool:
        for n, frame in enumerate(pool.imap(render, range(len(sched)), chunksize=8)):
            ffmpeg.stdin.write(frame)
            if n % 150 == 0:
                print(f'\r{n}/{len(sched)} frames', end='', flush=True)
    ffmpeg.stdin.close()
    ffmpeg.wait()
    print(f'\n{args.out}: {len(sched) / FPS:.0f} s')

    if args.clip:
        start = args.clip_start
        if start is None:
            hand = next((t for t, e in events if e == 'SWITCHING_TO_MPC'), 0.0)
            start = max(0.0, next(n for n, k in enumerate(sched) if frame_t[k] >= hand) / FPS - 3.0)
        subprocess.run(
            ['ffmpeg', '-y', '-loglevel', 'error', '-ss', f'{start:.2f}', '-t', str(args.clip_length),
             '-i', str(args.out), '-vf', 'fps=15,scale=800:-1:flags=lanczos', '-c:v', 'libwebp',
             '-q:v', '70', '-compression_level', '6', '-loop', '0', '-an', str(args.clip)], check=True)
        print(f'{args.clip}: {args.clip.stat().st_size / 1e6:.1f} MB')

if __name__ == '__main__':
    main()
