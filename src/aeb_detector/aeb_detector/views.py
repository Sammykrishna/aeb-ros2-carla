import cv2
import numpy as np


def wide_and_centre(img_bgr: np.ndarray, width_px: int) -> tuple[np.ndarray, np.ndarray, float, tuple[int, int]]:
    h_px, w_px = img_bgr.shape[:2]
    height_px = width_px * h_px // w_px
    x0, y0 = (w_px - width_px) // 2, (h_px - height_px) // 2
    wide = cv2.resize(img_bgr, (width_px, height_px), interpolation=cv2.INTER_AREA)
    return wide, img_bgr[y0:y0 + height_px, x0:x0 + width_px], w_px / width_px, (x0, y0)


def to_full_image(rows: np.ndarray, scale: float, corner_px: tuple[int, int]) -> np.ndarray:
    out = rows.copy()
    out[:, :4] = out[:, :4] * scale + np.tile(corner_px, 2)
    return out


def merge_views(wide: np.ndarray, mid: np.ndarray, max_overlap: float = 0.5) -> np.ndarray:
    # both views report a near car. overlap over the smaller box, since the crop cuts a wide car at its edge
    if len(wide) == 0 or len(mid) == 0:
        return np.vstack([wide, mid])
    size = np.minimum(wide[:, None, 2:4], mid[None, :, 2:4]) - np.maximum(wide[:, None, :2], mid[None, :, :2])
    shared = np.clip(size, 0.0, None).prod(axis=2)
    area_wide, area_mid = np.prod(wide[:, 2:4] - wide[:, :2], axis=1), np.prod(mid[:, 2:4] - mid[:, :2], axis=1)
    overlap = shared / np.minimum(area_wide[:, None], area_mid[None, :])
    keep = overlap.max(axis=0) < max_overlap
    return np.vstack([wide, mid[keep]])
