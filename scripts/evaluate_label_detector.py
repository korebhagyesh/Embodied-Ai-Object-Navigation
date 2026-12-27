import cv2
import csv
import json
import math
import time
import numpy as np

from train_label_detector import (
    ROOT, MODEL, MANIFEST,
    marker_box, crop_bounds,
    get_patch, features, propose_boxes
)

dictionary = cv2.aruco.getPredefinedDictionary(
    cv2.aruco.DICT_4X4_50
)

parameters = cv2.aruco.DetectorParameters_create()


def iou(a, b):

    x, y, w, h = a
    X, Y, W, H = b

    intersection = (
        max(0, min(x+w, X+W) - max(x, X))
        * max(0, min(y+h, Y+H) - max(y, Y))
    )

    union = w*h + W*H - intersection

    return intersection / union if union else 0


def read_aruco(gray):

    corners, ids, _ = cv2.aruco.detectMarkers(
        gray, dictionary, parameters=parameters
    )

    if ids is None:
        return []

    return [
        {
            'marker_id': int(marker_id),
            'corners': points.reshape(4, 2).tolist()
        }
        for points, marker_id in zip(
            corners, ids.flatten()
        )
    ]


def select_regions(gray, svm=None):

    boxes = propose_boxes(gray)

    if not boxes:
        return []

    if svm is None:

        ranked = sorted(
            boxes,
            key=lambda b: (
                abs(math.log(b[2] / b[3])),
                -min(b[2], b[3])
            )
        )

    else:

        X = np.asarray([
            features(get_patch(gray, box))
            for box in boxes
        ], dtype=np.float32)

        _, labels = svm.predict(X)

        _, margins = svm.predict(
            X, flags=cv2.ml.STAT_MODEL_RAW_OUTPUT
        )

        scored = [
            (abs(float(margin)), box)
            for box, label, margin in zip(
                boxes,
                labels.flatten(),
                margins.flatten()
            )
            if label == 1
        ]

        ranked = [
            box for _, box in sorted(
                scored, reverse=True
            )
        ]

    selected = []

    for box in ranked:

        if all(iou(box, b) < 0.45 for b in selected):
            selected.append(box)

        if len(selected) >= 20:
            break

    return selected


def decode_regions(gray, boxes, baseline):

    detections = list(baseline)

    for box in boxes:

        if any(
            iou(box, marker_box(d)) > 0.5
            for d in detections
        ):
            continue

        x, y, w, h = crop_bounds(gray, box)

        region = gray[y:y+h, x:x+w]

        scale = max(1.0, min(6.0, 160 / min(w, h)))

        enlarged = cv2.resize(
            region,
            (
                int(round(w * scale)),
                int(round(h * scale))
            ),
            interpolation=cv2.INTER_CUBIC
        )

        found = read_aruco(enlarged)

        if not found:

            enhanced = cv2.createCLAHE(
                clipLimit=2.0
            ).apply(enlarged)

            found = read_aruco(enhanced)

        for detection in found:

            points = np.array(detection['corners'])

            points[:, 0] *= w / enlarged.shape[1]
            points[:, 1] *= h / enlarged.shape[0]

            points[:, 0] += x
            points[:, 1] += y

            detection['corners'] = points.tolist()

            if not any(
                d['marker_id'] == detection['marker_id']
                and iou(
                    marker_box(d), marker_box(detection)
                ) > 0.3
                for d in detections
            ):
                detections.append(detection)

    return detections


def confirmed_hits(truth, predicted):

    return sum(
        any(
            t['marker_id'] == p['marker_id']
            and iou(marker_box(t), marker_box(p)) >= 0.5
            for p in predicted
        )
        for t in truth
    )


def conditions(gray, rng):

    yield 'clean', gray

    dark = np.clip(
        gray.astype(np.float32) * 0.35
        + 10
        + rng.normal(0, 4, gray.shape),
        0, 255
    ).astype(np.uint8)

    yield 'low_light', dark

    kernel = np.ones(
        (1, 9), dtype=np.float32
    ) / 9

    yield 'motion_blur', cv2.filter2D(
        gray, -1, kernel
    )

    small = cv2.resize(
        gray, None,
        fx=0.45, fy=0.45,
        interpolation=cv2.INTER_AREA
    )

    yield 'low_resolution', cv2.resize(
        small,
        (gray.shape[1], gray.shape[0]),
        interpolation=cv2.INTER_LINEAR
    )


def main():

    rng = np.random.default_rng(42)
    svm = cv2.ml.SVM_load(str(MODEL))

    records = json.loads(MANIFEST.read_text())

    test = [
        r for r in records
        if r['split'] == 'test'
        and r['markers']
    ]

    if not test:
        raise RuntimeError('No annotated test images')

    stats = {}

    for row in test:

        gray = cv2.imread(
            str(ROOT / row['file']),
            cv2.IMREAD_GRAYSCALE
        )

        truth = row['markers']

        for condition, image in conditions(gray, rng):

            s = stats.setdefault(condition, {
                'targets': 0,
                'baseline_hits': 0,
                'contour_hits': 0,
                'ml_hits': 0,
                'ml_region_hits': 0,
                'baseline_ms': 0.0,
                'contour_ms': 0.0,
                'ml_ms': 0.0,
                'frames': 0
            })

            start = time.perf_counter()
            baseline = read_aruco(image)
            baseline_ms = (
                time.perf_counter() - start
            ) * 1000

            start = time.perf_counter()

            contour_boxes = select_regions(image)

            contour = decode_regions(
                image, contour_boxes, baseline
            )

            contour_ms = baseline_ms + (
                time.perf_counter() - start
            ) * 1000

            start = time.perf_counter()

            ml_boxes = select_regions(image, svm)

            hybrid = decode_regions(
                image, ml_boxes, baseline
            )

            ml_ms = baseline_ms + (
                time.perf_counter() - start
            ) * 1000

            s['frames'] += 1
            s['targets'] += len(truth)

            s['baseline_hits'] += confirmed_hits(
                truth, baseline
            )

            s['contour_hits'] += confirmed_hits(
                truth, contour
            )

            s['ml_hits'] += confirmed_hits(
                truth, hybrid
            )

            s['ml_region_hits'] += sum(
                any(
                    iou(marker_box(t), box) >= 0.5
                    for box in ml_boxes
                )
                for t in truth
            )

            s['baseline_ms'] += baseline_ms
            s['contour_ms'] += contour_ms
            s['ml_ms'] += ml_ms

    results = []

    for condition, s in stats.items():

        n = s['targets']
        frames = s['frames']

        result = {
            'condition': condition,
            'known_targets': n,
            'baseline_recall': round(
                100*s['baseline_hits']/n, 2
            ),
            'contour_recall': round(
                100*s['contour_hits']/n, 2
            ),
            'ml_assisted_recall': round(
                100*s['ml_hits']/n, 2
            ),
            'ml_region_recall': round(
                100*s['ml_region_hits']/n, 2
            ),
            'baseline_ms': round(
                s['baseline_ms']/frames, 2
            ),
            'contour_ms': round(
                s['contour_ms']/frames, 2
            ),
            'ml_ms': round(
                s['ml_ms']/frames, 2
            )
        }

        results.append(result)

        print('\n', condition.upper())

        for key, value in result.items():
            print(f'{key}: {value}')

    output = ROOT / 'reports/perception_evaluation.csv'

    output.parent.mkdir(
        parents=True, exist_ok=True
    )

    with output.open('w', newline='') as file:

        writer = csv.DictWriter(
            file, fieldnames=results[0].keys()
        )

        writer.writeheader()
        writer.writerows(results)

    print('\nEvaluation saved to:', output)


if __name__ == '__main__':
    main()
