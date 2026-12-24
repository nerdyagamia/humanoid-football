"""The trained ball detector (YOLO11n from ball_detector_espcam.zip): any ball, any colour.

It needs onnxruntime, which setup.sh puts in the project's vendor folder.
"""
import os
import sys

import cv2
import numpy as np

SIZE = 512                       # the model takes 512 x 512 pictures only
VENDOR = os.path.join(os.path.dirname(os.path.realpath(__file__)), *['..'] * 3, 'vendor')


class BallModel:
    def __init__(self, path, confidence=0.35):
        if os.path.isdir(VENDOR) and VENDOR not in sys.path:
            sys.path.append(VENDOR)
        import onnxruntime
        options = onnxruntime.SessionOptions()
        options.intra_op_num_threads = 4                      # leave the rest to ROS
        self.net = onnxruntime.InferenceSession(path, options, providers=['CPUExecutionProvider'])
        self.input, self.confidence = self.net.get_inputs()[0].name, confidence

    def find(self, image):
        """BGR picture -> [(confidence, u, v, radius)] of every possible ball, best first."""
        height, width = image.shape[:2]
        k = SIZE / max(height, width)
        small = cv2.resize(image, (round(width * k), round(height * k)))
        top, left = (SIZE - small.shape[0]) // 2, (SIZE - small.shape[1]) // 2
        square = np.full((SIZE, SIZE, 3), 114, np.uint8)
        square[top:top + small.shape[0], left:left + small.shape[1]] = small
        blob = cv2.dnn.blobFromImage(square, 1 / 255, (SIZE, SIZE), swapRB=True)
        out = self.net.run(None, {self.input: blob})[0][0]    # x y w h, ball, goal, goal_post
        out = out[:, out[4] >= self.confidence]
        found = []
        for i in np.argsort(-out[4]):
            x, y, w, h, c = out[:5, i]
            u, v = (x - left) / k, (y - top) / k
            if all(np.hypot(u - f[1], v - f[2]) > f[3] for f in found):      # one per object
                found.append((float(c), float(u), float(v), float(max(w, h) / 2 / k)))
        return found
