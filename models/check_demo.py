"""Check class mapping, confidence and localization with the actual SITL detector."""
import argparse
import os
from pathlib import Path
import random

import cv2
import numpy as np

from infer_track.sim_recognition_node import YoloDetector
from train_demo import example


def samples(paths):
    if paths:
        for path in paths:
            frame = cv2.imread(str(path))
            if frame is None:
                raise ValueError(f'Cannot read {path}')
            yield path.name, frame, None
        return
    yield 'empty', np.full((480, 640, 3), 90, dtype=np.uint8), ()
    rng = random.Random(2026)
    for i in range(12):
        crop, label = example(rng)
        scene = np.full((480, 640, 3), 90, dtype=np.uint8)
        h, w = crop.shape[:2]
        scene[64:64+h, 144:144+w] = crop
        target = None
        if label:
            _, x, y, bw, bh = map(float, label.split())
            target = (144+x*w, 64+y*h, bw*w, bh*h)
        yield f'synthetic-{i:02}', scene, target if label else ()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('images', nargs='*', type=Path, help='One car_01 per input frame')
    args = parser.parse_args()
    if not os.getenv('MODEL_PATH') or not Path(os.environ['MODEL_PATH']).is_file():
        parser.error('Set MODEL_PATH to a local car_01 weight file')
    detector = YoloDetector(os.environ['MODEL_PATH'], device='cpu')
    if detector.model.names != {0: 'car_01'}:
        raise ValueError('Expected a single class named car_01')
    passed = total = 0
    for name, frame, target in samples(args.images):
        detections, x1, y1, x2, y2 = detector.detect(frame)
        ok = not detections and target == ()
        if detections:
            obj = detections[0]
            ok = target != () and obj['class_id'] == 1 and obj['confidence'] >= 0.6
            if target:
                x, y, w, h = target
                iw = max(0, min(x+w/2, x2)-max(x-w/2, x1))
                ih = max(0, min(y+h/2, y2)-max(y-h/2, y1))
                iou = iw*ih / (w*h + (x2-x1)*(y2-y1) - iw*ih)
                ok = ok and iou >= 0.5
        total += 1
        passed += int(ok)
        print('PASS' if ok else 'MISS', name, detections, (x1, y1, x2, y2))
    print(f'{passed}/{total} passed')
    if passed != total:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
