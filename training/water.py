#!/usr/bin/env python3
"""The training picture, as it would look in another pool: more water before it, of that pool's colour.

    training/water.py PACK --show out.jpg   # the same pictures in water after water, to look at
    training/water.py --self-test

Every team films in one or two pools, so a prop is learnt together with that pool's water. This puts more
water between the camera and the picture, the way water does it: what comes from the prop fades with
distance, colour by colour, and the water's own light takes its place.

    seen = prop * t + water * (1 - t),   t = exp(-b * distance)

The water's colour is that of a real picture of the pack, so it is always a pool that exists, and the
colours it swallows are the ones that pool is dark in. A recipe asks for it with `water: 0.5`, the share
of the pictures it is done to. `judge.py` says whether it is worth it.
"""
import argparse
import pathlib
import random
import sys

import cv2
import numpy as np

from common import pictures

FURTHER_M = 0.3, 3.5                 # how much more water
CLEAR = 0.03, 0.25                   # what every colour loses per metre: from pool water to a murky one
SWALLOWS = 0.05, 0.5                 # and the colour a pool is darkest in loses this much more


def waters(pack, many=1500) -> np.ndarray:
    """The colour (B, G, R) of the water in `many` pictures: a picture taken under water is mostly water."""
    found = pictures(pathlib.Path(pack) / 'images/train')
    out = []
    for p in random.Random(0).sample(found, min(many, len(found))):
        frame = cv2.imread(str(p), cv2.IMREAD_REDUCED_COLOR_8)
        if frame is None:
            continue
        b, g, r = np.median(frame.reshape(-1, 3), 0)
        if max(b, g) > 1.15 * r + 5:                             # grey, black and red ones are no water
            out.append((b, g, r))
    if len(out) < 20:
        raise SystemExit(f'only {len(out)} pictures of water under {pack}')
    return np.array(out, np.float32)


class Water:
    """One step of the trainer's own chain: takes and gives its `labels`, and changes the picture alone."""

    def __init__(self, bank, share):
        self.bank, self.share = bank, share

    def __call__(self, labels):
        if random.random() < self.share:
            labels['img'] = self.pour(labels['img'])
        return labels

    def pour(self, img):
        light = self.bank[random.randrange(len(self.bank))]
        lost = random.uniform(*CLEAR) + random.uniform(*SWALLOWS) * (1 - light / light.max())
        rows = np.linspace(-0.5, 0.5, img.shape[0], dtype=np.float32)
        far = random.uniform(*FURTHER_M) * (1 + random.uniform(-0.8, 0.8) * rows)     # the floor is nearer than the far wall
        t = np.exp(-far[:, None, None] * lost)
        return np.clip(img * t.astype(np.float32) + (light * (1 - t)).astype(np.float32), 0, 255).astype(np.uint8)


def trainer_with(water):
    """Ultralytics' trainer, with `water` put in front of its colour step: also after it stops making mosaics."""
    from ultralytics.data.augment import RandomHSV
    from ultralytics.models.yolo.detect import DetectionTrainer

    class InOtherWater(DetectionTrainer):
        def build_dataset(self, img_path, mode='train', batch=None):
            ds = super().build_dataset(img_path, mode, batch)
            if mode == 'train':
                build = ds.build_transforms

                def with_water(hyp=None):
                    chain = build(hyp)
                    at = next(k for k, s in enumerate(chain.transforms) if isinstance(s, RandomHSV))
                    chain.insert(at, water)
                    return chain
                ds.build_transforms = with_water
                ds.transforms = with_water(self.args)
            return ds
    return InOtherWater


def self_test() -> int:
    random.seed(0)
    bank = np.array([(200, 150, 20)], np.float32)               # a pool dark in red
    img = np.full((64, 48, 3), 128, np.uint8)
    img[:, 20:28] = (30, 30, 230)                               # a red pole
    step = Water(bank, 1.0)
    got = [step({'img': img, 'cls': 1})['img'].astype(int) for _ in range(200)]
    red = np.mean([g[:, 24, 2].mean() for g in got])
    apart = [np.abs(g[:, 24] - g[:, 5]).sum() for g in got]
    ok = (red < 200 and max(apart) < np.abs(img[:, 24].astype(int) - img[:, 5]).sum() + 64            # red fades, contrast only falls
          and all((g[:, 24, 2] >= g[:, 5, 2]).all() for g in got)                                      # and it stays the redder
          and got[0].shape == img.shape and np.array_equal(Water(bank, 0.0)({'img': img})['img'], img))
    print('self-test', 'ok' if ok else 'FAIL')
    return 0 if ok else 1


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('pack', nargs='?', type=pathlib.Path)
    ap.add_argument('--show', type=pathlib.Path)
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    if a.self_test:
        return self_test()
    if not a.pack or not a.show:
        ap.error('PACK --show out.jpg')
    bank = waters(a.pack.expanduser())
    print(len(bank), 'waters; middle', np.median(bank, 0).round().tolist())
    step, rows = Water(bank, 1.0), []
    for p in random.Random(3).sample(pictures(a.pack.expanduser() / 'images/train'), 6):
        img = cv2.imread(str(p))
        rows.append(np.hstack([cv2.resize(x, (320, 200)) for x in [img] + [step.pour(img) for _ in range(4)]]))
    cv2.imwrite(str(a.show), np.vstack(rows))
    return 0


if __name__ == '__main__':
    sys.exit(main())
