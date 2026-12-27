import cv2
import json
import hashlib

from pathlib import Path
from collections import Counter

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / 'data/perception'

dictionary = cv2.aruco.getPredefinedDictionary(
    cv2.aruco.DICT_4X4_50
)

parameters = cv2.aruco.DetectorParameters_create()

manifest = []
seen = set()

sessions = sorted(
    [p for p in DATA.iterdir() if p.is_dir()],
    key=lambda p: (
        not p.name.startswith('training_'),
        p.name
    )
)

for session in sessions:

    if session.name.startswith('training_'):
        split = 'train'
    elif session.name.startswith('testing_'):
        split = 'test'
    else:
        continue

    files = sorted(session.glob('*.png'))

    duplicates = 0
    unreadable = 0
    positive_frames = 0
    no_detection = 0
    marker_counts = Counter()

    for path in files:

        image = cv2.imread(str(path))

        if image is None:
            unreadable += 1
            continue

        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

        fingerprint = hashlib.sha256(
            gray.tobytes()
        ).hexdigest()

        if fingerprint in seen:
            duplicates += 1
            continue

        seen.add(fingerprint)

        corners, ids, _ = cv2.aruco.detectMarkers(
            gray,
            dictionary,
            parameters=parameters
        )

        markers = []

        if ids is not None:

            positive_frames += 1

            for marker_corners, marker_id in zip(
                corners, ids.flatten()
            ):

                marker_id = int(marker_id)
                marker_counts[marker_id] += 1

                markers.append({
                    'marker_id': marker_id,
                    'corners': marker_corners.reshape(
                        4, 2
                    ).tolist()
                })

        else:
            no_detection += 1

        manifest.append({
            'file': str(path.relative_to(ROOT)),
            'session': session.name,
            'split': split,
            'markers': markers
        })

    print(f'\nSESSION: {session.name}')
    print(f'Total images: {len(files)}')
    print(f'Exact duplicates: {duplicates}')
    print(f'Unreadable images: {unreadable}')
    print(f'Images with markers: {positive_frames}')
    print(f'Images without detected markers: {no_detection}')
    print(f'Marker counts: {dict(marker_counts)}')

output = DATA / 'manifest.json'

output.write_text(
    json.dumps(manifest, indent=2)
)

splits = Counter(row['split'] for row in manifest)

print('\n===== DATASET SUMMARY =====')
print(f'Unique usable images: {len(manifest)}')
print(f'Training images: {splits["train"]}')
print(f'Testing images: {splits["test"]}')
print(f'Annotations saved to: {output}')
