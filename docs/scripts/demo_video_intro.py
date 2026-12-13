#!/usr/bin/env python3
"""Prepends an animated SIGMA title card to a demo video and crossfades it into the first shot.

    python3 docs/scripts/demo_video_intro.py --video docs/media/sigma_demo_3laps.mp4 \\
        --out docs/media/sigma_demo_3laps.mp4 --facts "3 laps · CARLA Silverstone · tire friction 0.70 → 0.35"
    python3 docs/scripts/demo_video_intro.py --banner --ground frame.jpg --out docs/media/sigma_intro.webp \
        --facts "Online tire identification · grip-aware LTV-MPC · ROS 2 · CARLA"
"""
import argparse
import subprocess
import tempfile
from pathlib import Path

from PIL import Image, ImageDraw, ImageFilter, ImageFont

from demo_video_compose import DIM, FONT_DIR, FPS, H, INK, MPC, MUTED, W

LENGTH = 5.0
FADE = 0.8
WORDS = ['Supervised', 'Identification', 'and', 'Grip-aware', 'MPC', 'Adaptation']
INITIALS = {0, 1, 3, 4, 5}


def ease(t, start, length):
    """Rises from 0 to 1 over [start, start + length] with a cubic ease-out."""
    x = min(max((t - start) / length, 0.0), 1.0)
    return 1 - (1 - x) ** 3


def frame_at(t, ground, f, facts):
    zoom = 1.0 + 0.04 * t / LENGTH
    w, h = int(W * zoom), int(H * zoom)
    img = ground.resize((w, h), Image.LANCZOS).crop(((w - W) // 2, (h - H) // 2, (w - W) // 2 + W, (h - H) // 2 + H))
    layer = Image.new('RGBA', (W, H), (0, 0, 0, 0))
    d = ImageDraw.Draw(layer)

    def put(xy, string, font, colour, alpha, rise=0.0, anchor='la'):
        d.text((xy[0], xy[1] + 14 * (1 - rise)), string, font=font, fill=colour + (int(255 * alpha),), anchor=anchor)

    cx, cy = W / 2, H / 2 - 40
    a = ease(t, 0.1, 0.9)
    mark = ImageFont.truetype(str(FONT_DIR / 'Inter-Bold.ttf'), int(150 * (0.8 + 0.2 * a)))
    d.text((cx, cy - 70), 'Σ', font=mark, fill=MPC + (int(255 * a),), anchor='mm')
    a = ease(t, 0.6, 0.8)
    put((cx, cy + 40), 'SIGMA', f['word'], INK, a, a, 'mm')
    line = [(word[0], word[1:]) for word in WORDS]
    total = sum(f['line'].getlength(w + ' ') for w in WORDS) - f['line'].getlength(' ')
    x = cx - total / 2
    for n, (head, tail) in enumerate(line):
        a = ease(t, 1.2 + 0.12 * n, 0.6)
        put((x, cy + 92), head, f['line'], MPC if n in INITIALS else MUTED, a, a)
        x += f['line'].getlength(head)
        put((x, cy + 92), tail, f['line'], MUTED, a, a)
        x += f['line'].getlength(tail + ' ')
    a = ease(t, 2.2, 0.8)
    d.line((cx - 40, cy + 136, cx + 40, cy + 136), fill=DIM + (int(160 * a),), width=1)
    put((cx, cy + 160), facts, f['facts'], INK, a * 0.85, a, 'mm')
    img = img.convert('RGBA')
    img.alpha_composite(layer)
    return img.convert('RGB')


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--video', type=Path, help='video to prepend the card to')
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--facts', required=True, help='one line under the title')
    parser.add_argument('--ground', type=Path, help='background frame without the overlay; the first video frame by default')
    parser.add_argument('--crf', type=int, default=27)
    parser.add_argument('--banner', action='store_true',
                        help='write only the card, as an animated WebP that plays once, to --out')
    parser.add_argument('--still', type=float, default=None, help='write the card at this time as PNG and stop')
    args = parser.parse_args()
    if args.video is None and (args.ground is None or not args.banner):
        parser.error('--video is required unless --banner is given with --ground')
    f = {'word': ImageFont.truetype(str(FONT_DIR / 'Inter-Bold.ttf'), 56),
         'line': ImageFont.truetype(str(FONT_DIR / 'Inter-Medium.ttf'), 20),
         'facts': ImageFont.truetype(str(FONT_DIR / 'JetBrainsMono-Medium.ttf'), 15)}

    with tempfile.TemporaryDirectory() as tmp:
        first = args.ground or Path(tmp) / 'first.png'
        if args.ground is None:
            subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', str(args.video), '-frames:v', '1',
                            str(first)], check=True)
        ground = Image.open(first).convert('RGB').resize((W, H)).filter(ImageFilter.GaussianBlur(14))
        ground = Image.blend(ground, Image.new('RGB', ground.size, (6, 9, 13)), 0.62)
        if args.still is not None:
            frame_at(args.still, ground, f, args.facts).save(args.out)
            return
        if args.banner:
            # The card holds on its last frame, which is where the crossfade into the video would start
            rate = 20
            frames = [frame_at(n / rate, ground, f, args.facts).resize((900, 506), Image.LANCZOS)
                      for n in range(int((LENGTH - FADE) * rate) + 1)]
            frames[0].save(args.out, save_all=True, append_images=frames[1:], duration=1000 // rate,
                           loop=1, quality=80, method=6)
            return
        card = Path(tmp) / 'card.mp4'
        enc = subprocess.Popen(
            ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{W}x{H}',
             '-r', str(FPS), '-i', '-', '-c:v', 'libx264', '-crf', '18', '-pix_fmt', 'yuv420p', str(card)],
            stdin=subprocess.PIPE)
        for n in range(int(LENGTH * FPS)):
            enc.stdin.write(frame_at(n / FPS, ground, f, args.facts).tobytes())
        enc.stdin.close()
        enc.wait()
        # The output may overwrite the input, so ffmpeg writes beside it first
        joined = Path(tmp) / 'joined.mp4'
        subprocess.run(
            ['ffmpeg', '-y', '-loglevel', 'error', '-i', str(card), '-i', str(args.video), '-filter_complex',
             f'[0][1]xfade=transition=fade:duration={FADE}:offset={LENGTH - FADE},format=yuv420p',
             '-c:v', 'libx264', '-preset', 'slow', '-crf', str(args.crf), '-threads', '4',
             '-movflags', '+faststart', str(joined)], check=True)
        args.out.parent.mkdir(parents=True, exist_ok=True)
        joined.replace(args.out)


if __name__ == '__main__':
    main()
