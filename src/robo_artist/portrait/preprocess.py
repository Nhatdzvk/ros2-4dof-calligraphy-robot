"""Portrait foreground segmentation, bilateral smoothing, and CLAHE contrast enhancement."""

from __future__ import annotations

import cv2
import numpy as np
from scipy.ndimage import binary_fill_holes

from robo_artist.contracts import PortraitConfig


def _resize_working_image(img: np.ndarray, max_dim: int = 560, min_dim: int = 220) -> np.ndarray:
    h, w = img.shape[:2]
    longest = max(h, w)
    if longest > max_dim:
        scale = max_dim / float(longest)
        new_w, new_h = max(16, int(round(w * scale))), max(16, int(round(h * scale)))
        return cv2.resize(img, (new_w, new_h), interpolation=cv2.INTER_AREA)
    if longest < min_dim:
        scale = min_dim / float(longest)
        new_w, new_h = int(round(w * scale)), int(round(h * scale))
        return cv2.resize(img, (new_w, new_h), interpolation=cv2.INTER_CUBIC)
    return img.copy()


def _detect_subject_mask(bgr: np.ndarray, gray: np.ndarray) -> np.ndarray:
    h, w = gray.shape
    mask = np.zeros((h, w), dtype=np.uint8)

    # 1. Try OpenCV built-in frontal face Haar cascade
    face_box: tuple[int, int, int, int] | None = None
    cascade_path = cv2.data.haarcascades + "haarcascade_frontalface_default.xml"
    cascade = cv2.CascadeClassifier(cascade_path)
    if not cascade.empty():
        faces = cascade.detectMultiScale(
            gray,
            scaleFactor=1.1,
            minNeighbors=4,
            minSize=(max(24, w // 8), max(24, h // 8)),
        )
        if len(faces) > 0:
            # Pick largest detected face
            faces_sorted = sorted(faces, key=lambda r: int(r[2]) * int(r[3]), reverse=True)
            fx, fy, fw, fh = [int(v) for v in faces_sorted[0]]
            face_box = (fx, fy, fw, fh)

    if face_box is not None:
        fx, fy, fw, fh = face_box
        cx = fx + fw // 2
        cy_head = fy + int(0.45 * fh)
        # Head + hair crown ellipse
        cv2.ellipse(
            mask,
            (cx, cy_head),
            (int(0.78 * fw), int(0.95 * fh)),
            0.0,
            0.0,
            360.0,
            255,
            -1,
        )
        # Neck + shoulders bust ellipse
        cy_bust = min(h - 1, fy + int(1.65 * fh))
        cv2.ellipse(
            mask,
            (cx, cy_bust),
            (int(1.25 * fw), int(0.85 * fh)),
            0.0,
            180.0,
            360.0,
            255,
            -1,
        )
        cv2.rectangle(
            mask,
            (max(0, cx - int(1.20 * fw)), cy_head + int(0.35 * fh)),
            (min(w - 1, cx + int(1.20 * fw)), min(h - 1, fy + int(2.1 * fh))),
            255,
            -1,
        )
        return mask

    # 2. Fallback: estimate background color from outer border strip and segment salient subject
    border_px = max(4, min(h, w) // 20)
    border_samples = np.concatenate(
        [
            bgr[:border_px, :, :].reshape(-1, 3),
            bgr[-border_px:, :, :].reshape(-1, 3),
            bgr[:, :border_px, :].reshape(-1, 3),
            bgr[:, -border_px:, :].reshape(-1, 3),
        ],
        axis=0,
    )
    bg_median = np.median(border_samples, axis=0)
    color_diff = np.linalg.norm(bgr.astype(np.float32) - bg_median.astype(np.float32), axis=2)

    gx = cv2.Sobel(gray, cv2.CV_32F, 1, 0, ksize=3)
    gy = cv2.Sobel(gray, cv2.CV_32F, 0, 1, ksize=3)
    grad_mag = cv2.GaussianBlur(np.hypot(gx, gy), (9, 9), 0)

    # Suppress narrow outer frame noise while preserving portrait bust
    yy, xx = np.mgrid[0:h, 0:w]
    nx = (xx - 0.5 * w) / (0.48 * w)
    ny = (yy - 0.52 * h) / (0.48 * h)
    spatial_weight = np.clip(1.25 - 0.45 * (nx * nx + ny * ny), 0.25, 1.15)

    score = (color_diff + 0.35 * grad_mag) * spatial_weight
    thresh = max(18.0, float(np.percentile(score, 38.0)))
    fg_bool = score > thresh

    # Morphological cleanup & hole fill
    fg_u8 = (fg_bool.astype(np.uint8)) * 255
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (11, 11))
    fg_u8 = cv2.morphologyEx(fg_u8, cv2.MORPH_CLOSE, kernel)
    fg_u8 = cv2.morphologyEx(fg_u8, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
    filled = binary_fill_holes(fg_u8 > 0)

    # Keep largest connected component if reasonable; otherwise central portrait oval
    num_labels, labels, stats, _ = cv2.connectedComponentsWithStats(filled.astype(np.uint8), connectivity=8)
    if num_labels > 1:
        best_lbl = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        area_ratio = float(stats[best_lbl, cv2.CC_STAT_AREA]) / float(h * w)
        if 0.08 <= area_ratio <= 0.92:
            return np.where(labels == best_lbl, 255, 0).astype(np.uint8)

    cv2.ellipse(mask, (w // 2, int(0.52 * h)), (int(0.40 * w), int(0.44 * h)), 0, 0, 360, 255, -1)
    return mask


def preprocess_portrait(
    img_bgr: np.ndarray, cfg: PortraitConfig
) -> tuple[np.ndarray, np.ndarray]:
    """Segment portrait foreground and apply edge-preserving Bilateral + CLAHE enhancement.

    Returns:
        `(gray_enhanced_u8, fg_mask_u8)` at standardized working resolution.
    """
    arr = np.asarray(img_bgr)
    if arr.ndim == 2:
        bgr = cv2.cvtColor(arr.astype(np.uint8), cv2.COLOR_GRAY2BGR)
        alpha = None
    elif arr.ndim == 3 and arr.shape[2] == 4:
        resized_bgra = _resize_working_image(arr.astype(np.uint8))
        bgr = resized_bgra[:, :, :3]
        alpha = resized_bgra[:, :, 3]
    elif arr.ndim == 3 and arr.shape[2] == 3:
        bgr = _resize_working_image(arr.astype(np.uint8))
        alpha = None
    else:
        raise ValueError(f"Expected 2D grayscale or 3D BGR/BGRA image, got shape {arr.shape}")

    if alpha is None and arr.ndim == 2:
        bgr = _resize_working_image(bgr)

    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    if alpha is not None and np.any(alpha < 245) and np.any(alpha > 32):
        fg_mask_u8 = np.where(alpha > 32, 255, 0).astype(np.uint8)
    else:
        fg_mask_u8 = _detect_subject_mask(bgr, gray)

    filtered = cv2.bilateralFilter(
        gray,
        d=int(cfg.bilateral_d),
        sigmaColor=float(cfg.bilateral_sigma_color),
        sigmaSpace=float(cfg.bilateral_sigma_space),
    )
    clahe = cv2.createCLAHE(clipLimit=float(cfg.clahe_clip_limit), tileGridSize=(8, 8))
    enhanced = clahe.apply(filtered)

    # Whiten background outside subject mask so background clutter never spawns strokes
    gray_enhanced_u8 = np.where(fg_mask_u8 > 0, enhanced, 255).astype(np.uint8)
    return gray_enhanced_u8, fg_mask_u8
