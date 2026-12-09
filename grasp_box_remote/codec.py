"""图像无损 PNG 编解码、Base64 PNG Mask 编解码与 float16+LZ4 视差编解码。"""

from __future__ import annotations

import base64
from typing import List, Optional, Sequence, Tuple

import cv2
import lz4.frame
import numpy as np


def encode_png_lossless(image: np.ndarray, compression: int = 3) -> bytes:
    """将图像编码为无损 PNG 字节流（PNG 任意压缩级别 0~9 均严格无损）。"""
    if image is None or image.size == 0:
        raise ValueError("无法编码空图像为 PNG")
    comp = max(0, min(9, int(compression)))
    ok, buf = cv2.imencode(".png", image, [cv2.IMWRITE_PNG_COMPRESSION, comp])
    if not ok:
        raise ValueError("cv2.imencode('.png', ...) 失败")
    return buf.tobytes()


def decode_png_bytes(png_bytes: bytes, flags: int = cv2.IMREAD_UNCHANGED) -> np.ndarray:
    """将无损 PNG 字节流解码为 NumPy 数组。"""
    if not png_bytes:
        raise ValueError("PNG 字节流为空")
    arr = np.frombuffer(png_bytes, dtype=np.uint8)
    img = cv2.imdecode(arr, flags)
    if img is None:
        raise ValueError("PNG 解码失败")
    return img


def encode_mask_png_b64(mask: np.ndarray, compression: int = 3) -> str:
    """将二值 mask 规范化为 uint8 (0/255) 无损 PNG 并编码为 Base64 字符串。"""
    if mask is None or mask.ndim != 2 or mask.size == 0:
        raise ValueError(f"mask 必须为非空二维数组，当前 shape={getattr(mask, 'shape', None)}")
    binary = np.where(mask > 0, 255, 0).astype(np.uint8)
    png_bytes = encode_png_lossless(binary, compression=compression)
    return base64.b64encode(png_bytes).decode("ascii")


def decode_mask_png_b64(
    mask_png_b64: str,
    expected_shape: Optional[Tuple[int, int]] = None,
) -> np.ndarray:
    """解码服务端返回的 Base64 PNG mask 为 uint8 (H, W) 0/255 二值数组并校验尺寸。"""
    if not mask_png_b64:
        raise ValueError("target_mask_orig_png_b64 为空")
    try:
        png_bytes = base64.b64decode(mask_png_b64, validate=True)
    except Exception as exc:
        raise ValueError(f"Base64 解码 mask 失败：{exc}") from exc

    img = decode_png_bytes(png_bytes, flags=cv2.IMREAD_UNCHANGED)
    if img.ndim == 3:
        img = img[:, :, 0]
    if img.ndim != 2:
        raise ValueError(f"解码后的 mask 必须为二维数组，当前 shape={img.shape}")

    if expected_shape is not None:
        exp_h, exp_w = int(expected_shape[0]), int(expected_shape[1])
        if img.shape != (exp_h, exp_w):
            raise ValueError(
                f"mask 尺寸不匹配：解码得到 {img.shape}，期望 {(exp_h, exp_w)}"
            )

    return np.where(img > 0, 255, 0).astype(np.uint8)


def encode_disparity_lz4_b64(
    disparity: np.ndarray, dtype: str = "float16"
) -> Tuple[str, List[int]]:
    """将视差图转为指定浮点精度（默认 float16）、LZ4 压缩并 Base64 编码。"""
    if disparity is None or disparity.ndim != 2 or disparity.size == 0:
        raise ValueError(
            f"disparity 必须为非空二维数组，当前 shape={getattr(disparity, 'shape', None)}"
        )
    arr = np.ascontiguousarray(disparity, dtype=np.dtype(dtype))
    if not np.isfinite(arr).all():
        raise ValueError("待编码的视差图包含 NaN 或 Inf")
    compressed = lz4.frame.compress(arr.tobytes())
    b64_str = base64.b64encode(compressed).decode("ascii")
    return b64_str, [int(arr.shape[0]), int(arr.shape[1])]


def decode_disparity_lz4_b64(
    disparity_lz4_b64: str,
    disparity_shape: Sequence[int],
    disparity_dtype: str = "float16",
    expected_shape: Optional[Tuple[int, int]] = None,
) -> np.ndarray:
    """Base64 解码 + LZ4 解压还原视差图，严格校验 shape、字节长度及无 NaN/Inf。"""
    if not disparity_lz4_b64:
        raise ValueError("disparity_lz4_b64 为空")
    shape = tuple(int(v) for v in disparity_shape)
    if len(shape) != 2 or shape[0] <= 0 or shape[1] <= 0:
        raise ValueError(f"非法 disparity_shape：{disparity_shape}")
    if expected_shape is not None and shape != (int(expected_shape[0]), int(expected_shape[1])):
        raise ValueError(
            f"视差图尺寸与极线校正左图不一致：收到 {shape}，期望 {tuple(expected_shape)}"
        )

    np_dtype = np.dtype(disparity_dtype)
    try:
        compressed = base64.b64decode(disparity_lz4_b64, validate=True)
    except Exception as exc:
        raise ValueError(f"Base64 解码视差图失败：{exc}") from exc

    try:
        raw = lz4.frame.decompress(compressed)
    except Exception as exc:
        raise ValueError(f"LZ4 解压视差图失败：{exc}") from exc

    expected_bytes = shape[0] * shape[1] * np_dtype.itemsize
    if len(raw) != expected_bytes:
        raise ValueError(
            f"视差图解压字节数不匹配：收到 {len(raw)} bytes，"
            f"期望 {expected_bytes} bytes（shape={shape}, dtype={np_dtype}）"
        )

    disp = np.frombuffer(raw, dtype=np_dtype).reshape(shape).copy()
    if not np.isfinite(disp).all():
        n_nan = int(np.isnan(disp).sum())
        n_inf = int(np.isinf(disp).sum())
        raise ValueError(
            f"解压后的视差图包含非法数值：NaN={n_nan}, Inf={n_inf}"
        )
    return disp
