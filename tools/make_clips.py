#!/usr/bin/env python3
"""Make the clip file for the firmware: Xiao S3/data/clip.wav, uploaded with `pio run -t uploadfs`.

Usage: python3 tools/make_clips.py Voice/lizzie.mp3                   data/clip.wav = first variant
       python3 tools/make_clips.py Voice/lizzie.mp3 --use dip480     data/clip.wav = that variant
       python3 tools/make_clips.py Voice/lizzie.mp3 --compare        data/clip.wav = all variants in
                     turn, each announced by beeps (1 beep = first in VARIANTS, 2 = second, ...)
Needs ffmpeg on PATH. Output: 16 kHz mono 16-bit PCM WAV (canonical 44-byte header).
Every variant also gets a Voice/<name>.wav copy for listening on the Mac.

Each variant is (label, ffmpeg filter chain, normalise peak to -0.1 dBFS afterwards?).
"""
import argparse, array, math, os, subprocess, wave

ap = argparse.ArgumentParser()
ap.add_argument('src', nargs='?', default='Voice/steve.mp3')
ap.add_argument('--use', metavar='LABEL', help='variant to write to data/clip.wav')
ap.add_argument('--compare', action='store_true', help='write all variants, with beeps, to data/clip.wav')
args = ap.parse_args()
SRC = args.src
STEM = os.path.splitext(os.path.basename(SRC))[0]
RATE = 16000
CEIL = 0.989   # -0.1 dBFS

def source_peak_db(af='anull'):
    # Peak of the decoded 16 kHz mono source, after filter chain af, in dBFS (measured per file,
    # as the web page will).
    raw = subprocess.run(['ffmpeg', '-v', 'error', '-i', SRC, '-af', af, '-ac', '1', '-ar', str(RATE),
                          '-f', 'f32le', '-'], check=True, capture_output=True).stdout
    a = array.array('f'); a.frombytes(raw)
    return 20 * math.log10(max(abs(x) for x in a))

def loud(gain_db):
    # Unfiltered: gain so the peak would sit at -0.1 dBFS, plus gain_db more, into a
    # peak limiter (5 ms attack, 50 ms release) with its ceiling at -0.1 dBFS.
    norm_db = 20 * math.log10(CEIL) - source_peak_db()
    return (f'volume={norm_db + gain_db:.2f}dB,'
            f'alimiter=limit={CEIL}:attack=5:release=50:level=disabled:asc=1')

def tuned(eq, gain_db, ceil_db):
    # EQ first, then gain so the EQ'd peak would sit at the ceiling, plus gain_db more, into the
    # same peak limiter. Resampled to 16 kHz first, so the limiter sees the samples that are played.
    eq = f'aresample={RATE},{eq}'
    return (f'{eq},volume={ceil_db - source_peak_db(eq) + gain_db:.2f}dB,'
            f'alimiter=limit={10 ** (ceil_db / 20):.4f}:attack=5:release=50:level=disabled:asc=1')

# For the 28 mm speaker, which distorts on plain_lim6. In steve.mp3 a third of the energy is in
# 450-500 Hz, at or just below where speakers this size resonate (datasheets: typically 500-750 Hz),
# so it moves the cone a long way for little sound.
DIP480 = 'highpass=f=300:t=q:w=0.707,equalizer=f=480:t=o:w=1:g=-8'       # gentle high-pass + 480 Hz cut
HP500 = 'highpass=f=500:t=q:w=0.541,highpass=f=500:t=q:w=1.307'          # 4th-order Butterworth

def speaker_tuned(hp):
    # Earlier speaker-tuned chain: high-pass, presence boost, heavy compression + limiter.
    return (f'highpass=f={hp},highpass=f={hp},equalizer=f=2500:t=o:w=1.5:g=4,'
            'acompressor=threshold=0.01:ratio=20:attack=1:release=40:makeup=16,'
            'alimiter=limit=0.7:attack=0.5:release=20:level=disabled')

VARIANTS = [
    ('plain_lim6', loud(6), False),   # 1. CHOSEN (Nokia speaker): unfiltered, +6 dB into limiter
    ('plain_lim6_m6dB', loud(6) + ',volume=-6dB', False),  # 2. the same, 6 dB quieter
    ('dip480', tuned(DIP480, 6, -3), False),  # 3. 480 Hz cut, peaks at -3 dBFS
    ('hp500', tuned(HP500, 6, -3), False),    # 4. 500 Hz high-pass, peaks at -3 dBFS
    # ('plain_lim9', loud(9), False), # unfiltered, +9 dB into limiter (slightly worse by ear)
    # ('plain_norm', 'anull', True),  # unfiltered, gain only
    # ('hp600', speaker_tuned(600), True),
]

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

def process(af, normalise):
    raw = subprocess.run(['ffmpeg', '-v', 'error', '-i', SRC, '-ac', '1', '-ar', str(RATE),
                          '-af', af, '-f', 's16le', '-'], check=True, capture_output=True).stdout
    a = array.array('h'); a.frombytes(raw)
    if normalise:
        g = CEIL * 32768 / max(abs(x) for x in a)
        a = array.array('h', [max(-32767, min(32767, int(round(x * g)))) for x in a])
    n = 400; v = []
    for i in range(0, len(a) - n, n):
        s = sum(x * x for x in a[i:i + n]) / n
        if s > 0 and 10 * math.log10(s / 32768**2) > -40:
            v.append(s)
    pk = 20 * math.log10(max(abs(x) for x in a) / 32768)
    return a, 10 * math.log10(sum(v) / len(v) / 32768**2), pk

def write_wav(path, a):
    with wave.open(path, 'wb') as w:
        w.setnchannels(1); w.setsampwidth(2); w.setframerate(RATE); w.writeframes(a.tobytes())

def announce(n):
    # 0.6 s silence, n short quiet beeps, 0.4 s silence.
    out = [0] * int(0.6 * RATE)
    m = int(0.08 * RATE)
    for _ in range(n):
        out += [int(4000 * math.sin(math.pi * i / m) * math.sin(2 * math.pi * 1500 * i / RATE))
                for i in range(m)]
        out += [0] * int(0.12 * RATE)
    return array.array('h', out + [0] * int(0.4 * RATE))

labels = [v[0] for v in VARIANTS]
use = args.use or labels[0]
if use not in labels:
    ap.error(f'--use must be one of: {", ".join(labels)}')

data_dir = os.path.join(ROOT, 'Xiao S3', 'data')
clip_path = os.path.join(data_dir, 'clip.wav')
os.makedirs(data_dir, exist_ok=True)
sequence = array.array('h')
for i, (label, af, norm) in enumerate(VARIANTS):
    a, vr, pk = process(af, norm)
    write_wav(os.path.join(ROOT, 'Voice', f'{STEM}_16mm_{label}.wav'), a)
    sequence += announce(i + 1) + a
    to_clip = label == use and not args.compare
    if to_clip:
        write_wav(clip_path, a)
    print(f'{i + 1}. {label}: {len(a)} samples ({len(a) / RATE:.2f} s), peak {pk:.1f} dBFS, '
          f'voiced RMS {vr:.1f} dBFS{"  -> data/clip.wav" if to_clip else ""}')
if args.compare:
    write_wav(clip_path, sequence)
    print(f'comparison: {len(sequence) / RATE:.1f} s, {2 * len(sequence) / 1024:.0f} KiB -> data/clip.wav')
