"""Detector interface: RGB frame -> 2D oriented boxes per colour class."""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


@dataclass
class Detection2D:
    color: str
    confidence: float
    corners: np.ndarray = field(repr=False)  # (4, 2) image pixels

    @property
    def center(self) -> np.ndarray:
        return self.corners.mean(axis=0)


class Detector:
    name = "base"

    def detect(self, rgb: np.ndarray) -> list[Detection2D]:
        raise NotImplementedError

    def close(self) -> None:
        return None
