#!/usr/bin/env python3
"""Build extra TRAINING images that target the weaknesses found in the first model.

Leaves the original dataset untouched and never adds anything to valid/ or test/, so runs stay
comparable. Writes to <out>/train/{images,labels} and data/urc_aug.yaml (original train + extras).

1. Rotated copies (sideways bottles). The first model missed bottles lying on their side: only
   17% of training bottles are sideways. Every training image with an upright bottle gets one
   copy turned 90 degrees (direction random), and so does a share of hammer images, since a dropped
   hammer lies at any angle. A 90 degree turn maps axis-aligned boxes exactly, so labels stay tight.

2. Far-away objects (distant hammers/bottles). The first model found 0 of 55 small hammers. Large,
   fully visible hammers and bottles are cut out of training images, shrunk to distant-object
   size, brightness-matched, and blended onto real field photos. Objects are cut along their outline
   (GrabCut), not as rectangles, and cut-outs that fail or are mostly a hand are dropped, so the model
   cannot learn "small rectangular patch = object".
   They are placed on the lower part of the frame and never overlap existing boxes. Existing
   labels in the background photo are kept.

Run after prepare_dataset.py:
    yolo/py yolo/augment_dataset.py
    yolo/py yolo/train.py --data yolo/data/urc_aug.yaml --name yolo11s_640_aug
"""
import argparse
import random
import shutil
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cv2
import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
BOTTLE, MALLET, HAMMER = 0, 1, 2
MAX_SIDE = 1280  # copies are saved at most this size; training runs at 640-960


def read_labels(img_path):
    lbl = Path(str(img_path).replace('/images/', '/labels/')).with_suffix('.txt')
    return [[int(r[0])] + [float(v) for v in r[1:5]]
            for r in (l.split() for l in lbl.read_text().splitlines() if l.strip())]


def shrink(im):
    h, w = im.shape[:2]
    s = MAX_SIDE / max(h, w)
    return cv2.resize(im, (round(w * s), round(h * s)), interpolation=cv2.INTER_AREA) if s < 1 else im


def save(out_dir, stem, im, rows):
    cv2.imwrite(str(out_dir / 'images' / f'{stem}.jpg'), im, [cv2.IMWRITE_JPEG_QUALITY, 92])
    (out_dir / 'labels' / f'{stem}.txt').write_text(
        ''.join(f'{c} {cx:.6f} {cy:.6f} {w:.6f} {h:.6f}\n' for c, cx, cy, w, h in rows))
    return out_dir / 'images' / f'{stem}.jpg'


def rotate(im, rows, cw):
    if cw:  # (x, y) -> (1 - y, x)
        return (cv2.rotate(im, cv2.ROTATE_90_CLOCKWISE),
                [[c, 1 - cy, cx, h, w] for c, cx, cy, w, h in rows])
    # counter-clockwise: (x, y) -> (y, 1 - x)
    return (cv2.rotate(im, cv2.ROTATE_90_COUNTERCLOCKWISE),
            [[c, cy, 1 - cx, h, w] for c, cx, cy, w, h in rows])


def terrain_fraction(im):
    hsv = cv2.cvtColor(cv2.resize(im, (160, 120)), cv2.COLOR_BGR2HSV)
    # red/orange/tan ground: hue 0-25 (OpenCV 0-180), moderate saturation, not dark
    m = cv2.inRange(hsv, (0, 40, 60), (25, 210, 255)) | cv2.inRange(hsv, (170, 40, 60), (180, 210, 255))
    return (m > 0).mean()


def terrain_bottom(im):
    """Share of ground-coloured pixels in the lower half: field photos, not furniture or screenshots."""
    h = im.shape[0]
    return terrain_fraction(im[h // 2:])


def looks_like_screenshot(im):
    """Editor/desktop screenshots have big areas of one exact colour (UI panels); photos don't.
    Pure black/white are ignored so letterboxed or overexposed photos are not flagged."""
    g = cv2.cvtColor(cv2.resize(im, (320, 240), interpolation=cv2.INTER_NEAREST), cv2.COLOR_BGR2GRAY)
    hist = np.bincount(g.ravel(), minlength=256)[6:250]
    return hist.max() / g.size > 0.06


def good_spot(region):
    """Paste spot must be lit and textured: not a black letterbox bar or a flat surface."""
    g = cv2.cvtColor(region, cv2.COLOR_BGR2GRAY)
    return g.mean() > 30 and g.std() > 4


def cut_out(args):
    """Segment the object inside its box with GrabCut. Returns (bgr, alpha) or None if it fails:
    too little / too much foreground (segmentation failed) or mostly skin (a hand holding it)."""
    patch, rect = args
    mask = np.zeros(patch.shape[:2], np.uint8)
    try:
        cv2.grabCut(patch, mask, rect, np.zeros((1, 65)), np.zeros((1, 65)), 4, cv2.GC_INIT_WITH_RECT)
    except cv2.error:
        return None
    x, y, w, h = rect
    fg = np.isin(mask, (cv2.GC_FGD, cv2.GC_PR_FGD))[y:y + h, x:x + w]
    obj = patch[y:y + h, x:x + w]
    if not 0.15 < fg.mean() < 0.95:
        return None
    ycc = cv2.cvtColor(obj, cv2.COLOR_BGR2YCrCb)
    skin = cv2.inRange(ycc, (0, 135, 85), (255, 180, 135)) > 0
    if (skin & fg).sum() > 0.2 * fg.sum():
        return None
    return obj, fg.astype(np.float32)


def paste(bg, crop, alpha, x0, y0):
    h, w = crop.shape[:2]
    region = bg[y0:y0 + h, x0:x0 + w].astype(np.float32)
    c = crop.astype(np.float32)
    # match lighting halfway to the spot it lands in: same scene, different sun/exposure
    gain = 0.5 + 0.5 * (region.mean() + 1) / (c.mean() + 1)
    c = np.clip(c * np.clip(gain, 0.6, 1.6), 0, 255)
    c = cv2.GaussianBlur(c, (0, 0), 0.5)
    a = cv2.GaussianBlur(alpha, (0, 0), 0.7)[..., None]  # soften the cut edge
    bg[y0:y0 + h, x0:x0 + w] = (a * c + (1 - a) * region).astype(np.uint8)


def overlaps(box, boxes, pad):
    x0, y0, x1, y1 = box
    return any(x0 < bx1 + pad and x1 > bx0 - pad and y0 < by1 + pad and y1 > by0 - pad
               for bx0, by0, bx1, by1 in boxes)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--train-list', default=str(HERE / 'data/train.txt'))
    ap.add_argument('--out', default=str(Path.home() / 'Pictures/URC_dataset/augmented'))
    ap.add_argument('--hammer-rotate-frac', type=float, default=0.5)
    ap.add_argument('--n-synthetic', type=int, default=1500)
    ap.add_argument('--seed', type=int, default=0)
    args = ap.parse_args()
    rng = random.Random(args.seed)

    out = Path(args.out) / 'train'
    if out.exists():
        shutil.rmtree(out)  # always rebuilt from scratch by this script
    (out / 'images').mkdir(parents=True)
    (out / 'labels').mkdir(parents=True)

    train = [Path(p) for p in Path(args.train_list).read_text().split()]
    made = []
    crops = {BOTTLE: [], HAMMER: []}
    backgrounds = []
    n_rot = {BOTTLE: 0, HAMMER: 0}
    n_screens = 0

    for i, p in enumerate(train):
        rows = read_labels(p)
        im = cv2.imread(str(p))
        H, W = im.shape[:2]
        classes = {r[0] for r in rows}

        # --- 1. rotated copies
        upright_bottle = any(c == BOTTLE and h * H > 1.2 * w * W for c, _, _, w, h in rows)
        rotate_hammer = HAMMER in classes and rng.random() < args.hammer_rotate_frac
        if upright_bottle or rotate_hammer:
            rim, rrows = rotate(shrink(im), rows, cw=rng.random() < 0.5)
            made.append(save(out, f'rot_{p.stem}', rim, rrows))
            n_rot[BOTTLE if upright_bottle else HAMMER] += 1

        # --- collect cut-out sources: large, fully visible, not clipped by the frame
        for c, cx, cy, w, h in rows:
            if c in crops and w * h > 0.02 and min(w * W, h * H) >= 40 \
                    and 0.01 < cx - w / 2 and cx + w / 2 < 0.99 and 0.01 < cy - h / 2 and cy + h / 2 < 0.99:
                bx0, by0, bw, bh = (cx - w / 2) * W, (cy - h / 2) * H, w * W, h * H
                m = 0.15 * max(bw, bh)
                X0, Y0 = int(max(0, bx0 - m)), int(max(0, by0 - m))
                X1, Y1 = int(min(W, bx0 + bw + m)), int(min(H, by0 + bh + m))
                s = min(1.0, 240 / max(X1 - X0, Y1 - Y0))  # pasted at <= ~77 px; 240 is plenty
                patch = cv2.resize(im[Y0:Y1, X0:X1], None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
                rect = (int((bx0 - X0) * s), int((by0 - Y0) * s), max(2, int(bw * s)), max(2, int(bh * s)))
                crops[c].append((patch, rect))

        # --- collect field backgrounds: photos that already hold a small, distant object (so they
        #     are real search scenes) or empty photos that are mostly ground. Never a mallet scene,
        #     so pastes don't crowd the class that is already strong.
        small_obj = any(c != MALLET and w * h < 0.01 for c, _, _, w, h in rows)
        if MALLET not in classes and all(w * h < 0.05 for _, _, _, w, h in rows):
            tb = terrain_bottom(im)
            if ((small_obj and tb > 0.3) or (not rows and tb > 0.6)):
                if looks_like_screenshot(im):
                    n_screens += 1
                else:
                    backgrounds.append(p)
        if i % 2000 == 0:
            print(f'  scanned {i}/{len(train)}')

    for c in crops:
        with ProcessPoolExecutor() as ex:
            segs = list(ex.map(cut_out, crops[c], chunksize=16))
        print(f'  class {c}: {sum(x is not None for x in segs)}/{len(segs)} cut-outs kept after segmentation checks')
        crops[c] = [x for x in segs if x is not None]
    print(f'rotated copies: {n_rot[BOTTLE]} with upright bottles, {n_rot[HAMMER]} hammer-only')
    print(f'cut-out pool: {len(crops[BOTTLE])} bottles, {len(crops[HAMMER])} hammers; '
          f'{len(backgrounds)} field backgrounds ({n_screens} screenshots skipped)')

    # --- 2. far-away objects on desert backgrounds
    n_obj = {BOTTLE: 0, HAMMER: 0}
    for k in range(args.n_synthetic if backgrounds else 0):
        bp = rng.choice(backgrounds)
        bg = shrink(cv2.imread(str(bp)))
        H, W = bg.shape[:2]
        rows = read_labels(bp)
        boxes = [((cx - w / 2) * W, (cy - h / 2) * H, (cx + w / 2) * W, (cy + h / 2) * H)
                 for _, cx, cy, w, h in rows]
        for _ in range(rng.choice([1, 1, 2, 2, 3])):
            c = HAMMER if rng.random() < 0.6 else BOTTLE
            crop, alpha = rng.choice(crops[c])
            k90 = rng.choice([0, 1, 2, 3]) if c == HAMMER else (rng.choice([0, 1, 3]) if rng.random() < 0.5 else 0)
            crop, alpha = np.rot90(crop, k90), np.rot90(alpha, k90)
            if rng.random() < 0.5:
                crop, alpha = crop[:, ::-1], alpha[:, ::-1]
            ch, cw = crop.shape[:2]
            long_side = W * rng.uniform(0.012, 0.06)  # 15-77 px across a 1280 px frame
            s = long_side / max(ch, cw)
            nw, nh = max(4, round(cw * s)), max(4, round(ch * s))
            small = cv2.resize(np.ascontiguousarray(crop), (nw, nh), interpolation=cv2.INTER_AREA)
            small_a = cv2.resize(np.ascontiguousarray(alpha), (nw, nh), interpolation=cv2.INTER_AREA)
            for _try in range(30):
                x0 = rng.randint(0, W - nw - 1)
                y0 = rng.randint(int(0.35 * H), H - nh - 1)  # on the ground, not in the sky
                box = (x0, y0, x0 + nw, y0 + nh)
                pad = max(nw, nh)
                around = bg[max(0, y0 - pad):y0 + nh + pad, max(0, x0 - pad):x0 + nw + pad]
                if not overlaps(box, boxes, pad=0.02 * W) and good_spot(around):
                    paste(bg, small, small_a, x0, y0)
                    boxes.append(box)
                    rows.append([c, (x0 + nw / 2) / W, (y0 + nh / 2) / H, nw / W, nh / H])
                    n_obj[c] += 1
                    break
        made.append(save(out, f'far_{k:05d}_{bp.stem[:60]}', bg, rows))

    print(f'synthetic images: {args.n_synthetic} with {n_obj[HAMMER]} far hammers, {n_obj[BOTTLE]} far bottles')

    data_dir = HERE / 'data'
    (data_dir / 'train_aug.txt').write_text(''.join(f'{p}\n' for p in train + made))
    cfg = yaml.safe_load((data_dir / 'urc.yaml').read_text())
    cfg['train'] = 'train_aug.txt'
    (data_dir / 'urc_aug.yaml').write_text(yaml.safe_dump(cfg, sort_keys=False))
    print(f'\n{len(made)} extra images in {out}\ntraining set: {len(train)} original + {len(made)} extra'
          f'\nwrote {data_dir / "urc_aug.yaml"} (valid/test unchanged)')


if __name__ == '__main__':
    main()
