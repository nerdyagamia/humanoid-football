"""Set the ball and goal colours by clicking on them.

ros2 run humanoid_behavior pick_colours --source http://robotcam.local:81/stream
ros2 run humanoid_behavior pick_colours --source photo.jpg

Click the ball a few times (light and dark side), press g, click the goal posts a few
times, press s to print the two lines for vision_real.yaml. c clears, q quits.
"""
import argparse
import os

import cv2
import numpy as np

from .vision import colour_mask


def limits(samples):
    """HSV limits [low..., high...] around clicked samples (N, 3), red wrap included."""
    s = np.asarray(samples, float)
    angle = np.angle(np.exp(1j * s[:, 0] * np.pi / 90).mean()) * 90 / np.pi
    off = (s[:, 0] - angle + 90) % 180 - 90
    low, high = angle + off.min() - 4, angle + off.max() + 4
    return [int(round(low)) % 180, int(max(40, s[:, 1].min() - 50)), int(max(30, s[:, 2].min() - 50)),
            int(round(high)) % 180, 255, 255]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', default='0')
    args, _ = parser.parse_known_args()
    still = cv2.imread(args.source) if os.path.isfile(args.source) else None
    capture = None if still is not None else cv2.VideoCapture(
        int(args.source) if args.source.isdigit() else args.source)
    picked, name, frame = {'ball': [], 'goal': []}, 'ball', [None]

    def click(event, x, y, _flags, _param):
        if event == cv2.EVENT_LBUTTONDOWN and frame[0] is not None:
            hsv = cv2.cvtColor(frame[0], cv2.COLOR_BGR2HSV)
            patch = hsv[max(0, y - 2):y + 3, max(0, x - 2):x + 3].reshape(-1, 3)
            picked[name].append(np.median(patch, axis=0))
    cv2.namedWindow('pick colours')
    cv2.setMouseCallback('pick colours', click)
    while True:
        if capture is not None:
            ok, image = capture.read()
            if not ok:
                raise SystemExit(f'no picture from {args.source}')
        else:
            image = still
        frame[0], shown = image, image.copy()
        if picked[name]:
            mask = colour_mask(cv2.cvtColor(image, cv2.COLOR_BGR2HSV), limits(picked[name]))
            shown[mask > 0] = (255, 0, 255)
        cv2.putText(shown, f'click the {name}   g: goal  b: ball  c: clear  s: show  q: quit',
                    (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
        cv2.imshow('pick colours', shown)
        key = cv2.waitKey(30) & 0xFF
        if key in (ord('g'), ord('b')):
            name = 'goal' if key == ord('g') else 'ball'
        elif key == ord('c'):
            picked[name] = []
        elif key == ord('s'):
            for each, samples in picked.items():
                if samples:
                    print(f'    {each}_hsv: {limits(samples)}', flush=True)
        elif key in (ord('q'), 27):
            break
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
