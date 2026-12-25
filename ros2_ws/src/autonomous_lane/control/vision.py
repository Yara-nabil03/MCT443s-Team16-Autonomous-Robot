"""Scanline black-tape lane detector for both Gazebo simulation and real Pi Camera.

Default environment variables preserve the exact Gazebo simulation behavior:
  DARK_THRESH=65, SCANLINE_FRAC=0.85, ADAPTIVE_TAPE=0, CAMERA_FLIP=0.
On real Raspberry Pi hardware, hardware_common.py enables ADAPTIVE_TAPE=1 so
black electrical tape is detected reliably across varying room lighting.
"""
from math import nan
from os import environ

DARK_THRESH = int(environ.get('DARK_THRESH', '65'))
DARK_DROP = int(environ.get('DARK_DROP', '38'))
SCANLINE_FRAC = float(environ.get('SCANLINE_FRAC', '0.85'))
ADAPTIVE_TAPE = environ.get('ADAPTIVE_TAPE', '0').lower() in ('1', 'true', 'yes')
CAMERA_FLIP = environ.get('CAMERA_FLIP', '0').lower() in ('1', 'true', 'yes')


def _extract_row_max_channels(img, row_idx):
    """Return list of width pixel brightness values (max RGB channel) for one row."""
    w = img.width
    enc = img.encoding
    start = row_idx * img.step
    data = img.data

    if enc in ('rgb8', 'bgr8'):
        if img.step < 3 * w or len(data) < (row_idx + 1) * img.step:
            return None
        row = data[start:start + 3 * w]
        vals = [max(row[3 * x], row[3 * x + 1], row[3 * x + 2]) for x in range(w)]
    elif enc in ('rgba8', 'bgra8'):
        if img.step < 4 * w or len(data) < (row_idx + 1) * img.step:
            return None
        row = data[start:start + 4 * w]
        vals = [max(row[4 * x], row[4 * x + 1], row[4 * x + 2]) for x in range(w)]
    elif enc == 'mono8':
        if img.step < w or len(data) < (row_idx + 1) * img.step:
            return None
        vals = list(data[start:start + w])
    elif enc in ('yuv422_yuy2', 'yuyv'):
        if img.step < 2 * w or len(data) < (row_idx + 1) * img.step:
            return None
        row = data[start:start + 2 * w]
        vals = [row[2 * x] for x in range(w)]
    else:
        return None

    if CAMERA_FLIP:
        vals.reverse()
    return vals


def observe_details(img):
    w, h = img.width, img.height
    row_idx = int(SCANLINE_FRAC * h)
    if CAMERA_FLIP:
        sample_row = max(0, min(h - 1, h - 1 - row_idx))
    else:
        sample_row = max(0, min(h - 1, row_idx))

    out = dict(error=nan, valid=False, row=row_idx, centers=[], pair=None)
    if w < 32 or h < 10:
        return out

    if not ADAPTIVE_TAPE:
        vals = _extract_row_max_channels(img, sample_row)
        if vals is None:
            return out
        dark = [v < DARK_THRESH for v in vals]
        max_tape_frac = 0.10
    else:
        # Real-hardware mode: average a 5-row vertical band to suppress noise,
        # then classify pixels that are dark relative to both floor brightness and DARK_THRESH.
        rows = []
        for dr in (-2, -1, 0, 1, 2):
            r = max(0, min(h - 1, sample_row + dr))
            rv = _extract_row_max_channels(img, r)
            if rv is None:
                return out
            rows.append(rv)
        n_rows = len(rows)
        vals = [sum(r[x] for r in rows) / n_rows for x in range(w)]
        sorted_vals = sorted(vals)
        floor_ref = sorted_vals[int(0.75 * (w - 1))]
        eff_thresh = max(DARK_THRESH, floor_ref - DARK_DROP)
        eff_thresh = min(eff_thresh, floor_ref - 18.0) if floor_ref > 40.0 else DARK_THRESH
        dark = [v < eff_thresh for v in vals]
        max_tape_frac = 0.16

    if sum(dark) > 0.45 * w:
        return out

    centers = []
    a = None
    min_run = 2 if ADAPTIVE_TAPE else 1
    for x, on in enumerate(dark + [False]):
        if on and a is None:
            a = x
        if not on and a is not None:
            if 0 < a and x < w and min_run <= x - a <= max_tape_frac * w:
                centers.append((a + x - 1) / 2)
            a = None

    mid = (w - 1) / 2
    pairs = [
        (a, b)
        for a, b in zip(centers, centers[1:])
        if a < mid < b and 0.15 * w < b - a < 0.95 * w
    ]
    out.update(valid=True, centers=centers)
    if pairs:
        a, b = pairs[0]
        out.update(pair=(a, b), error=((a + b) / 2 - mid) * 320 / w)
    return out


def observe(img):
    result = observe_details(img)
    return result['error'], result['valid']
