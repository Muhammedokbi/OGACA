"""Ardışık segmentasyon maskelerini zamansal olarak yumuşatır."""

from collections import deque

import numpy as np


class TemporalBlender:
    def __init__(self, window: int = 5) -> None:
        if window < 1:
            raise ValueError("Zamansal pencere en az bir kare olmalıdır.")
        self.window = window
        self._drivable_area = deque(maxlen=window)
        self._lane_lines = deque(maxlen=window)

    def update(self, drivable_area_mask: np.ndarray, lane_line_mask: np.ndarray) -> None:
        self._drivable_area.append(drivable_area_mask.astype(np.float32))
        self._lane_lines.append(lane_line_mask.astype(np.float32))

    def blend(self, frame: np.ndarray) -> np.ndarray:
        if not self._drivable_area:
            return frame
        output = self._blend_mask(
            frame, self._drivable_area, color=(0, 200, 0), min_alpha=0.15, max_alpha=0.55
        )
        return self._blend_mask(
            output, self._lane_lines, color=(0, 0, 255), min_alpha=0.20, max_alpha=0.70
        )

    @staticmethod
    def _blend_mask(frame, history, color, min_alpha, max_alpha):
        frequency = np.mean(np.stack(history, axis=0), axis=0)
        overlay = np.zeros_like(frame, dtype=np.uint8)
        overlay[frequency > 0] = color
        alpha = np.clip(frequency * max_alpha, min_alpha, max_alpha)[:, :, np.newaxis]
        mask = (frequency > 0)[:, :, np.newaxis]
        blended = (frame * (1 - alpha) + overlay * alpha).astype(np.uint8)
        return np.where(mask, blended, frame)

    @property
    def ready(self) -> bool:
        return len(self._drivable_area) >= self.window

