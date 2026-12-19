#!/usr/bin/env python3
"""Validate a YOLO-format dataset and write the data yaml Ultralytics trains from.

Expects Ultralytics/Roboflow layout:
    <root>/train/images/*.jpg   <root>/train/labels/*.txt
    <root>/valid/images/...     (optional; 'val' also accepted)
    <root>/test/images/...      (optional)
    <root>/data.yaml            (optional; source of class names, also checked one level up)

If there is no validation split, one is carved out of train. The split is grouped by
source image: Roboflow names augmented copies '<orig>.rf.<hash>.jpg', so all copies of
one photo land on the same side and validation scores are not inflated by near-duplicates.

Writes data/train.txt, data/val.txt (and data/test.txt) and data/urc.yaml. No images are copied.
"""
import argparse
import collections
import random
import sys
from pathlib import Path

import yaml

IMG_EXT = {'.jpg', '.jpeg', '.png', '.bmp', '.webp'}
HERE = Path(__file__).resolve().parent


def find_split(root, names):
    for n in names:
        d = root / n / 'images'
        if d.is_dir():
            return d
    return None


def label_for(img):
    parts = list(img.parts)
    i = len(parts) - 1 - parts[::-1].index('images')
    parts[i] = 'labels'
    return Path(*parts).with_suffix('.txt')


def source_key(img):
    return img.name.split('.rf.')[0] if '.rf.' in img.name else img.stem


def check(images, nc_hint):
    stats = collections.Counter()
    cls_hist = collections.Counter()
    problems = []
    for img in images:
        lbl = label_for(img)
        if not lbl.exists():
            stats['missing_label'] += 1
            continue
        lines = [l.split() for l in lbl.read_text().splitlines() if l.strip()]
        if not lines:
            stats['empty_label'] += 1
        for l in lines:
            try:
                c, vals = int(l[0]), [float(v) for v in l[1:]]
            except ValueError:
                problems.append(f'{lbl}: unparsable line {l}')
                continue
            if len(vals) != 4:
                stats['polygon_rows'] += 1
            if any(v < 0 or v > 1.0001 for v in vals):
                problems.append(f'{lbl}: coords outside [0,1]: {l}')
            if nc_hint is not None and c >= nc_hint:
                problems.append(f'{lbl}: class id {c} >= nc {nc_hint}')
            cls_hist[c] += 1
        stats['boxes'] += len(lines)
    return stats, cls_hist, problems


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--root', default=str(Path.home() / 'Pictures/URC_dataset/dataset'))
    ap.add_argument('--val-frac', type=float, default=0.15)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--out', default=str(HERE / 'data'))
    args = ap.parse_args()

    root = Path(args.root).expanduser().resolve()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    names = None
    for cand in (root / 'data.yaml', root.parent / 'data.yaml'):
        if cand.exists():
            meta = yaml.safe_load(cand.read_text())
            names = meta.get('names')
            if isinstance(names, dict):
                names = [names[k] for k in sorted(names)]
            print(f'class names from {cand}: {names}')
            break

    train_dir = find_split(root, ['train'])
    if train_dir is None:
        sys.exit(f'no {root}/train/images directory')
    val_dir = find_split(root, ['valid', 'val'])
    test_dir = find_split(root, ['test'])

    def imgs(d):
        return sorted(p for p in d.iterdir() if p.suffix.lower() in IMG_EXT) if d else []

    splits = {'train': imgs(train_dir), 'val': imgs(val_dir), 'test': imgs(test_dir)}

    if not splits['val']:
        groups = collections.defaultdict(list)
        for p in splits['train']:
            groups[source_key(p)].append(p)
        keys = sorted(groups)
        random.Random(args.seed).shuffle(keys)
        n_val = max(1, round(len(keys) * args.val_frac))
        val_keys = set(keys[:n_val])
        splits['val'] = sorted(p for k in val_keys for p in groups[k])
        splits['train'] = sorted(p for k in keys[n_val:] for p in groups[k])
        print(f'no val split found: grouped split of {len(keys)} source images '
              f'-> {len(keys) - n_val} train / {n_val} val sources')

    nc_hint = len(names) if names else None
    all_cls = collections.Counter()
    fatal = False
    for split, files in splits.items():
        if not files:
            continue
        stats, hist, problems = check(files, nc_hint)
        all_cls.update(hist)
        print(f'\n[{split}] images={len(files)} boxes={stats["boxes"]} '
              f'missing_label={stats["missing_label"]} empty_label={stats["empty_label"]}')
        if stats['missing_label'] == len(files):
            print('  !! no label files at all: is the copy finished, or are labels elsewhere?')
            fatal = True
        if stats['polygon_rows']:
            print(f'  note: {stats["polygon_rows"]} polygon rows (segmentation labels); '
                  'detect training converts them to boxes')
        for pr in problems[:10]:
            print('  !!', pr)
        if problems:
            print(f'  !! {len(problems)} label problems total')
            fatal = True
        (out / f'{split}.txt').write_text(''.join(f'{p}\n' for p in files))

    if not names:
        nc = (max(all_cls) + 1) if all_cls else 0
        names = [f'class_{i}' for i in range(nc)]
        print(f'\n!! no data.yaml found: using placeholder names {names}; edit {out / "urc.yaml"}')

    print('\nboxes per class:')
    for i, n in enumerate(names):
        print(f'  {i:2d} {n:<24} {all_cls.get(i, 0)}')

    cfg = {'path': str(out), 'train': 'train.txt', 'val': 'val.txt', 'names': dict(enumerate(names))}
    if splits['test']:
        cfg['test'] = 'test.txt'
    (out / 'urc.yaml').write_text(yaml.safe_dump(cfg, sort_keys=False))
    print(f'\nwrote {out / "urc.yaml"}')
    sys.exit(1 if fatal else 0)


if __name__ == '__main__':
    main()
