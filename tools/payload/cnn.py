"""Payload-hook CNN: shared image preprocessing and live laptop inference.

The Colab notebook (train_cnn.ipynb) imports preprocess() from this file, copied
into the dataset by extract_frames.py, so training and live inference prepare
images identically. Live inference needs onnxruntime and opencv-python.
"""
import base64
import json
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np

INPUT_HEIGHT, INPUT_WIDTH = 160, 120  # Keeps the camera's 320x240 portrait aspect.
MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)  # ImageNet, for the pretrained backbone.
STD = np.array([0.229, 0.224, 0.225], dtype=np.float32)


def preprocess(jpeg):
    """JPEG bytes -> float32 CHW array, RGB, resized and normalized."""
    import cv2
    image = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError('invalid JPEG frame')
    image = cv2.resize(image, (INPUT_WIDTH, INPUT_HEIGHT), interpolation=cv2.INTER_AREA)
    image = (image[:, :, ::-1].astype(np.float32) / 255. - MEAN) / STD
    return np.ascontiguousarray(image.transpose(2, 0, 1))


class CnnEstimator(object):
    """ONNX model exported by the notebook: one logit for 'this drone's hook is caught'."""

    def __init__(self, path):
        import onnxruntime
        path = Path(path)
        meta = json.loads(path.with_suffix('.json').read_text())
        if (meta.get('version') != 1 or meta.get('input') != [3, INPUT_HEIGHT, INPUT_WIDTH]):
            raise ValueError('CNN metadata does not match this preprocessing; re-export the model')
        self.session = onnxruntime.InferenceSession(str(path), providers=['CPUExecutionProvider'])
        self.input = self.session.get_inputs()[0].name

    def probability(self, jpeg):
        logit = float(self.session.run(None, {self.input: preprocess(jpeg)[None]})[0].reshape(-1)[0])
        return 1. / (1. + np.exp(-np.clip(logit, -50., 50.)))


class LiveCnn(object):
    """Score a drone's newest camera frame at up to `rate` Hz; keep (time, p) history."""

    def __init__(self, estimator, latest_frame, rate=5.):
        self.estimator, self.latest_frame, self.period = estimator, latest_frame, 1. / rate
        self.lock = threading.Lock()
        self.history = deque(maxlen=600)
        self.error = None
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        last = None
        while True:
            frame, received = self.latest_frame()
            if frame is not None and received != last:
                last = received
                try:
                    p = self.estimator.probability(base64.b64decode(frame['data']))
                    with self.lock:
                        self.history.append((received, p))
                    self.error = None
                except (ValueError, KeyError, TypeError) as error:
                    self.error = str(error)
            time.sleep(self.period)

    def since(self, start):
        with self.lock:
            return [p for received, p in self.history if received >= start]
