"""Classify the left and right halves in the StackChan camera view."""

import cv2
import numpy as np

from .scene import COLORS

LABELS = {'red': '赤', 'blue': '青', 'green': '緑'}
POSITIONS = ('左', '右')
DEFAULT_HSV = {
    'red':   {'h': (170, 10), 's': (100, 255), 'v': (60, 255)},
    'blue':  {'h': (100, 130), 's': (100, 255), 'v': (60, 255)},
    'green': {'h': (35, 85), 's': (100, 255), 'v': (60, 255)},
}
DEFAULT_REGIONS = [
    0.0, 0.0, 0.5, 1.0,
    0.5, 0.0, 1.0, 1.0,
]


def regions(values):
    """Two normalized (left, top, right, bottom) boxes in image order."""
    if len(values) != 8:
        raise ValueError('regions needs four coordinates per position')
    boxes = [tuple(values[i:i+4]) for i in range(0, 8, 4)]
    previous = 0
    for left, top, right, bottom in boxes:
        if not (previous <= left < right <= 1 and 0 <= top < bottom <= 1):
            raise ValueError('Use two non-overlapping regions from left to right in [0, 1]')
        previous = right
    return boxes


def pixel_boxes(image, boxes):
    height, width = image.shape[:2]
    return [(round(x0*width), round(y0*height), round(x1*width), round(y1*height))
            for x0, y0, x1, y1 in boxes]


def locate(image, boxes, min_fraction, colors=COLORS, hsv=DEFAULT_HSV):
    """Count each connected patch once, in the region containing its center."""
    h, s, v = cv2.split(cv2.cvtColor(image, cv2.COLOR_BGR2HSV))
    candidates = [[] for _ in boxes]
    kernel = np.ones((3, 3), np.uint8)
    rows, cols = h.shape
    margin = max(1, round(cols * 0.02))
    for color in colors:
        h0, h1 = hsv[color]['h']
        s0, s1 = hsv[color]['s']
        v0, v1 = hsv[color]['v']
        hue = (h >= h0) & (h <= h1) if h0 <= h1 else (h >= h0) | (h <= h1)
        mask = (hue & (s >= s0) & (s <= s1) & (v >= v0) & (v <= v1)).astype(np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        _, _, stats, centers = cv2.connectedComponentsWithStats(mask)
        for (cx, cy), (x, y, width, height, area) in zip(centers[1:], stats[1:]):
            for slot, (x0, y0, x1, y1) in zip(candidates, boxes):
                if x0 <= cx < x1 and y0 <= cy < y1:
                    minimum = (x1 - x0) * (y1 - y0) * min_fraction
                    if area >= max(12, minimum):
                        clipped = min(x, y, cols - x - width, rows - y - height) < margin
                        slot.append((color, cx, cy, clipped))
                    break
    return tuple(slot[0] if len(slot) == 1 else None for slot in candidates)


def detect(image, boxes, min_fraction, colors=COLORS, hsv=DEFAULT_HSV):
    objects = locate(image, boxes, min_fraction, colors, hsv)
    return tuple(obj[0] if obj else None for obj in objects)


def preview(image, boxes, layout, objects=None):
    view = cv2.resize(image, None, fx=3, fy=3, interpolation=cv2.INTER_NEAREST)
    for name, color, (x0, y0, x1, y1) in zip('LR', layout, boxes):
        start = (3*x0, 3*y0)
        cv2.rectangle(view, start, (3*x1-1, 3*y1-1), (255, 255, 255), 1)
        label = f'{name}: {color or "?"}'
        for ink, thickness in [((0, 0, 0), 3), ((255, 255, 255), 1)]:
            cv2.putText(view, label, (3*x0+4, 3*y0+18), cv2.FONT_HERSHEY_SIMPLEX,
                        0.5, ink, thickness, cv2.LINE_AA)
    for obj in objects or ():
        if obj:
            _, u, v, _ = obj
            point = (round(3*u), round(3*v))
            for ink, thickness in [((0, 0, 0), 3), ((255, 255, 255), 1)]:
                cv2.drawMarker(view, point, ink, cv2.MARKER_CROSS, 17, thickness)
    return view
