import cv2
import json
import numpy as np

from pathlib import Path
from collections import defaultdict

ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / 'data/perception/manifest.json'
MODEL = ROOT / 'models/inventory_label_svm.xml'

HOG = cv2.HOGDescriptor(
    (32, 32),
    (16, 16),
    (8, 8),
    (8, 8),
    9
)


def marker_box(marker):

    points = np.array(marker['corners'])

    x, y = np.floor(points.min(axis=0)).astype(int)
    x2, y2 = np.ceil(points.max(axis=0)).astype(int)

    return int(x), int(y), int(x2-x+1), int(y2-y+1)


def crop_bounds(gray, box):

    x, y, w, h = box
    side = max(w, h) * 1.25

    cx = x + w / 2
    cy = y + h / 2

    x1 = max(0, int(cx - side / 2))
    y1 = max(0, int(cy - side / 2))
    x2 = min(gray.shape[1], int(cx + side / 2))
    y2 = min(gray.shape[0], int(cy + side / 2))

    return x1, y1, x2-x1, y2-y1


def get_patch(gray, box):

    x, y, w, h = crop_bounds(gray, box)

    return cv2.resize(
        gray[y:y+h, x:x+w],
        (32, 32)
    )


def features(patch):

    return HOG.compute(patch).flatten()


def overlaps(a, b):

    x, y, w, h = a
    X, Y, W, H = b

    return (
        max(x, X) < min(x+w, X+W)
        and max(y, Y) < min(y+h, Y+H)
    )


def propose_boxes(gray):

    masks = [
        cv2.threshold(
            gray, 0, 255,
            cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU
        )[1],

        cv2.adaptiveThreshold(
            gray, 255,
            cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
            cv2.THRESH_BINARY_INV, 31, 5
        )
    ]

    boxes = set()

    for mask in masks:

        contours, _ = cv2.findContours(
            mask,
            cv2.RETR_LIST,
            cv2.CHAIN_APPROX_SIMPLE
        )

        for contour in contours:

            x, y, w, h = cv2.boundingRect(contour)

            if (
                10 <= w <= 220
                and 10 <= h <= 220
                and 0.5 <= w / h <= 2.0
            ):
                boxes.add((x, y, w, h))

    return sorted(boxes)


def augment(patch, rng):

    yield patch

    for _ in range(5):

        matrix = cv2.getRotationMatrix2D(
            (15.5, 15.5),
            float(rng.uniform(-12, 12)),
            float(rng.uniform(0.9, 1.1))
        )

        image = cv2.warpAffine(
            patch, matrix, (32, 32),
            borderMode=cv2.BORDER_REPLICATE
        )

        image = np.clip(
            image.astype(np.float32)
            * rng.uniform(0.65, 1.35)
            + rng.uniform(-20, 20),
            0, 255
        ).astype(np.uint8)

        if rng.random() < 0.5:
            image = cv2.GaussianBlur(image, (3, 3), 0)

        yield image


def main():

    rng = np.random.default_rng(42)

    records = json.loads(MANIFEST.read_text())

    groups = defaultdict(list)

    for row in records:

        if row['split'] != 'train':
            continue

        for marker in row['markers']:
            groups[marker['marker_id']].append(
                (row, marker)
            )

    positives = []
    negatives = []
    selected_frames = {}

    for marker_id, samples in sorted(groups.items()):

        count = min(30, len(samples))

        indices = np.linspace(
            0, len(samples)-1,
            count, dtype=int
        )

        print(f'Marker {marker_id}: {count} base samples')

        for index in indices:

            row, marker = samples[index]

            gray = cv2.imread(
                str(ROOT / row['file']),
                cv2.IMREAD_GRAYSCALE
            )

            patch = get_patch(
                gray, marker_box(marker)
            )

            for variant in augment(patch, rng):
                positives.append(features(variant))

            selected_frames[row['file']] = row

    for row in selected_frames.values():

        gray = cv2.imread(
            str(ROOT / row['file']),
            cv2.IMREAD_GRAYSCALE
        )

        truth = [
            marker_box(m)
            for m in row['markers']
        ]

        candidates = propose_boxes(gray)

        rng.shuffle(candidates)

        accepted = 0

        for box in candidates:

            expanded = crop_bounds(gray, box)

            if any(overlaps(expanded, t) for t in truth):
                continue

            negatives.append(
                features(get_patch(gray, box))
            )

            accepted += 1

            if accepted >= 10:
                break

    if not positives or not negatives:
        raise RuntimeError('Insufficient training samples')

    if len(negatives) > len(positives):

        indices = rng.choice(
            len(negatives),
            len(positives),
            replace=False
        )

        negatives = [
            negatives[i] for i in indices
        ]

    X = np.asarray(
        positives + negatives,
        dtype=np.float32
    )

    y = np.asarray(
        [1] * len(positives)
        + [-1] * len(negatives),
        dtype=np.int32
    )

    svm = cv2.ml.SVM_create()

    svm.setType(cv2.ml.SVM_C_SVC)
    svm.setKernel(cv2.ml.SVM_LINEAR)
    svm.setC(1.0)

    svm.train(
        X,
        cv2.ml.ROW_SAMPLE,
        y
    )

    MODEL.parent.mkdir(
        parents=True, exist_ok=True
    )

    svm.save(str(MODEL))

    print('\n===== TRAINING COMPLETE =====')
    print(f'Positive patches: {len(positives)}')
    print(f'Negative patches: {len(negatives)}')
    print(f'HOG features per patch: {X.shape[1]}')
    print(f'Model saved to: {MODEL}')


if __name__ == '__main__':
    main()
