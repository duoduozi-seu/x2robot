"""模块 2：Ada5000 双独立 FastAPI 服务客户端与无损编解码。"""

from .client import (
    DisparityResponse,
    DualRemoteClient,
    PairInferenceResult,
    RemoteServiceError,
    SlotNotOccupiedError,
    TargetMaskResponse,
    generate_request_id,
)
from .codec import (
    decode_disparity_lz4_b64,
    decode_mask_png_b64,
    decode_png_bytes,
    encode_disparity_lz4_b64,
    encode_mask_png_b64,
    encode_png_lossless,
)

__all__ = [
    "DisparityResponse",
    "DualRemoteClient",
    "PairInferenceResult",
    "RemoteServiceError",
    "SlotNotOccupiedError",
    "TargetMaskResponse",
    "decode_disparity_lz4_b64",
    "decode_mask_png_b64",
    "decode_png_bytes",
    "encode_disparity_lz4_b64",
    "encode_mask_png_b64",
    "encode_png_lossless",
    "generate_request_id",
]
