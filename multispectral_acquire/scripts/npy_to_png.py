#!/usr/bin/env python3
"""Convert the raw .npy pixels of a session to PNG, as normal mode stores them.

    npy_to_png.py SESSION_DIR [--delete-npy] [--jobs N] [--dry-run]

Calibration mode stores the pixels of every image (visible, LWIR and the LiDAR
images) as .npy (docs/dataset.md, Calibration mode): the very array normal
mode PNG-encodes (np.save of the same cv_image), so the conversion is
lossless. Each PNG is written next to its .npy, read back and compared with
the array; only then the frame's yaml says `storage: png` and, with
--delete-npy, the .npy is removed. Intermediate frames (<frame>_<n>) are
converted the same way. Needs numpy and OpenCV, not ROS: run it on a copy of
the dataset. Exit code 1 if any file could not be converted or verified.
"""
import argparse
import os
import re
import sys
from multiprocessing import Pool

import cv2
import numpy as np

STORAGE_NPY = re.compile(r'^( *)storage: npy$', re.M)


def convert(args):
    npy, delete, dry = args
    png = npy[:-4] + '.png'
    yml = npy[:-4] + '.yaml'
    if dry:
        return 'dry', npy
    try:
        a = np.load(npy, allow_pickle=False)
        tmp = png + '.tmp.png'
        if not cv2.imwrite(tmp, a):
            return 'error', '%s: PNG encoding failed' % npy
        b = cv2.imread(tmp, cv2.IMREAD_UNCHANGED)
        if b is None or b.shape != a.shape or b.dtype != a.dtype or not np.array_equal(a, b):
            os.remove(tmp)
            return 'error', '%s: PNG does not read back as the same array' % npy
        os.replace(tmp, png)
        if os.path.exists(yml):
            text = open(yml).read()
            new, n = STORAGE_NPY.subn(r'\1storage: png', text)
            if n == 1:  # image.storage (cameras) or top-level storage (LiDAR images)
                with open(yml + '.tmp', 'w') as f:
                    f.write(new)
                os.replace(yml + '.tmp', yml)
        if delete:
            os.remove(npy)
        return 'ok', npy
    except Exception as e:  # report and go on with the rest
        return 'error', '%s: %s' % (npy, e)


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('session', help='session folder (calib_<date> or mult_<date>)')
    p.add_argument('--delete-npy', action='store_true', help='remove each .npy once its PNG is verified')
    p.add_argument('--jobs', type=int, default=os.cpu_count(), help='parallel conversions (default: all CPUs)')
    p.add_argument('--dry-run', action='store_true', help='only count the .npy files')
    a = p.parse_args()
    files = sorted(os.path.join(r, f) for r, _, fs in os.walk(a.session) for f in fs if f.endswith('.npy'))
    if not files:
        print('no .npy files under %s' % a.session)
        return 0
    errors, done = [], 0
    with Pool(max(1, a.jobs)) as pool:
        for i, (status, info) in enumerate(pool.imap_unordered(
                convert, [(f, a.delete_npy, a.dry_run) for f in files], chunksize=8), 1):
            if status == 'error':
                errors.append(info)
            elif status == 'ok':
                done += 1
            if i % 500 == 0 or i == len(files):
                print('%d/%d' % (i, len(files)), flush=True)
    print('%s: %d .npy, %d converted%s, %d errors' % (
        a.session, len(files), done, ' and removed' if a.delete_npy else '', len(errors)))
    for e in errors[:20]:
        print('  ' + e)
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main())
