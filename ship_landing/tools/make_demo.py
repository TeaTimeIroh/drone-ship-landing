#!/usr/bin/env python3
"""Cut a recorded landing to the flight and make the GIF, which is shown speeded up.

    python3 tools/make_demo.py results/demo results/demo_flight

The first folder holds chase.mp4 and frames.csv from the demo_recorder node, the second
the flight's own recording (hold.csv). Both carry simulation time, which is how the
flight is found in the video. Written next to the video:

    demo.mp4    from the take-off to a few seconds after the touchdown, at true speed,
                with nothing drawn on it and nothing left out in between
    demo.gif    the same at 3 times the speed, smaller, if ffmpeg is installed. A landing
                takes about 80 s, which is too long and too large for a README; the
                speed is the same throughout and nothing is cut.

Options: --before S seconds kept before the flight's recording begins, which is the
climb off the deck (default 14), --after S seconds kept after touchdown (default 6),
--speed N of the GIF (default 3, 1 for true speed), --width W of the GIF in pixels
(default 800), --fps F of the GIF (default 10).
"""
import argparse
import csv
import shutil
import subprocess
import sys
from pathlib import Path

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ship_landing.demo_video import flight_span  # noqa: E402


def find_video(folder):
    for name in ('chase.mp4', 'chase.avi'):
        if (folder / name).exists():
            return folder / name
    raise SystemExit(f'No chase.mp4 in {folder}. Record one with the demo_recorder node first.')


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('demo', type=Path, help='folder with chase.mp4 and frames.csv')
    parser.add_argument('flight', type=Path, help='folder with the hold.csv of the same flight')
    parser.add_argument('--before', type=float, default=14.0)
    parser.add_argument('--after', type=float, default=6.0)
    parser.add_argument('--speed', type=float, default=3.0)
    parser.add_argument('--width', type=int, default=800)
    parser.add_argument('--fps', type=int, default=10)
    args = parser.parse_args()

    video = find_video(args.demo)
    with open(args.demo / 'frames.csv', newline='') as handle:
        stamps = [float(row['time']) for row in csv.DictReader(handle)]
    start, end, touchdown = flight_span(args.flight / 'hold.csv', args.before, args.after)
    if stamps[-1] < start or stamps[0] > end:
        raise SystemExit(
            f'The video covers simulation time {stamps[0]:.0f} to {stamps[-1]:.0f} s and the flight '
            f'{start:.0f} to {end:.0f} s: these are not the same flight.')
    if touchdown is None:
        print('The flight never reached touchdown; keeping the video to its last row.')

    source = cv2.VideoCapture(str(video))
    fps = source.get(cv2.CAP_PROP_FPS) or 20.0
    size = (int(source.get(cv2.CAP_PROP_FRAME_WIDTH)), int(source.get(cv2.CAP_PROP_FRAME_HEIGHT)))
    out_path = args.demo / 'demo.mp4'
    out = cv2.VideoWriter(str(out_path), cv2.VideoWriter_fourcc(*'mp4v'), fps, size)
    if not out.isOpened():
        raise SystemExit('OpenCV could not open demo.mp4 for writing')
    written = 0
    for stamp in stamps:
        ok, frame = source.read()
        if not ok:
            break
        if start <= stamp <= end:
            out.write(frame)
            written += 1
    source.release()
    out.release()
    if not written:
        raise SystemExit('No frame of the video falls inside the flight')
    print(f'{out_path}: {written / fps:.0f} s at true speed')

    if shutil.which('ffmpeg'):
        gif = args.demo / 'demo.gif'
        chain = (f'setpts=PTS/{args.speed},fps={args.fps},scale={args.width}:-1:flags=lanczos,split[a][b];'
                 '[a]palettegen=max_colors=64:stats_mode=diff[p];[b][p]paletteuse=dither=none:diff_mode=rectangle')
        done = subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', str(out_path), '-vf', chain, str(gif)])
        if done.returncode == 0:
            print(f'{gif}: {written / fps / args.speed:.0f} s at {args.speed:g} times the speed, '
                  f'{gif.stat().st_size / 1e6:.1f} MB')
        else:
            print('ffmpeg could not make the GIF; demo.mp4 is complete')
    else:
        print('ffmpeg is not installed, so no GIF: sudo apt install ffmpeg')


if __name__ == '__main__':
    main()
