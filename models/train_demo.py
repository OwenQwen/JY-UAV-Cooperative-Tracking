"""Train a small, single-class detector for the Jiangyin SDF car from scratch."""
from pathlib import Path
import random

import cv2
import numpy as np
import torch
from ultralytics import YOLO


def example(rng, size=352):
    """Draw an overhead view using the proportions of car_01 in jiangyin_drone.sdf."""
    img = np.full((size, size, 3), rng.randint(45, 220), np.uint8)
    split = rng.randint(0, size)
    img[split:] = rng.choice([(55, 55, 55), (150, 160, 175), (188, 192, 197)])
    for _ in range(6):
        color = rng.choice([(30, 112, 33), (14, 21, 190), (36, 36, 36), (196, 125, 46)])
        cv2.circle(img, (rng.randrange(size), rng.randrange(size)), rng.randint(8, 85),
                   color, -1, cv2.LINE_AA)
    if rng.random() < 0.08:
        return img, ''
    scale = rng.uniform(12, 65)
    theta = rng.uniform(0, 360) if rng.random() > .3 else rng.choice([0, 90, 180, 270])
    if rng.random() < .5:
        img[::2] = (img[::2]*.85).astype(np.uint8)
    if rng.random() < .5:
        img[:, ::3] = (img[:, ::3]*.9).astype(np.uint8)
    margin = int(scale * 2.58)
    x, y = (rng.randint(margin, size-margin) for _ in range(2))
    rot = cv2.getRotationMatrix2D((0, 0), theta, scale)
    rot[:, 2] = x, y

    def box(cx, cy, w, h, color):
        pts = np.array([[cx+i*w/2, cy+j*h/2, 1] for i, j in
                        [(-1, -1), (1, -1), (1, 1), (-1, 1)]])
        polygon = np.rint(pts @ rot.T).astype(np.int32)
        cv2.fillConvexPoly(img, polygon, color, cv2.LINE_AA)
        return polygon

    cv2.circle(img, (x, y), round(1.5*scale), (13, 205, 240), -1, cv2.LINE_AA)
    if rng.random() < .6:
        box(.25, .15, 4.6, 2.3, (54, 54, 54))
    parts = [box(i*1.6, j*1.1, .7, .3, (22, 22, 22)) for i in (-1, 1) for j in (-1, 1)]
    parts.append(box(0, 0, 4.5, 2, (52, 52, 208)))
    box(0, 0, 2.2, 1.8, (235, 155, 53))
    left, top, w, h = cv2.boundingRect(np.concatenate(parts))
    img = cv2.convertScaleAbs(img, alpha=rng.uniform(.7, 1.12))
    return img, f'0 {(left+w/2)/size} {(top+h/2)/size} {w/size} {h/size}\n'


def main():
    torch.set_num_threads(4)
    rng = random.Random(1001)
    root = Path('car_demo').resolve()
    for split, count in [('train', 240), ('val', 48)]:
        for group in ['images', 'labels']:
            (root/group/split).mkdir(parents=True, exist_ok=True)
        for i in range(count):
            img, label = example(rng)
            cv2.imwrite(str(root/'images'/split/f'{i}.png'), img)
            (root/'labels'/split/f'{i}.txt').write_text(label)
    data = root/'data.yaml'
    data.write_text(f'path: {root}\ntrain: images/train\nval: images/val\nnames: [car_01]\n')
    model = YOLO(str(Path(__file__).with_name('car_demo.yaml')), task='detect')
    model.train(data=str(data), device='cpu', epochs=40, batch=16, imgsz=352,
                workers=0, project=str(root), name='run', optimizer='AdamW',
                lr0=.002, warmup_epochs=1, pretrained=False, amp=False, seed=1001,
                mosaic=0, translate=.03, scale=.1, hsv_s=.2, hsv_v=.12, plots=False)


if __name__ == '__main__':
    main()
