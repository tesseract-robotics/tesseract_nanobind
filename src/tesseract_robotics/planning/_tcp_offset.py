"""Resolve the same link-to-TCP transform for path sampling and rate checks."""

import numpy as np

from tesseract_robotics.common import Isometry3d, LinkId, ManipulatorInfo, determinant
from tesseract_robotics.environment import Environment
from tesseract_robotics.planning.errors import TCPOffsetError


def resolve_tcp_offset(env: Environment, info: ManipulatorInfo) -> tuple[Isometry3d, str | None]:
    """Resolve the requested tool once, including group TCPs and locator callbacks."""
    requested = info.tcp_offset
    name = requested.name() if isinstance(requested, LinkId) else None
    label = f"TCP offset {name!r}" if name is not None else "Explicit TCP offset"
    try:
        offset = env.findTCPOffset(info)
    except RuntimeError as error:
        raise TCPOffsetError(
            f"Cannot resolve {label} for group {info.manipulator!r}: {error}"
        ) from error
    if not np.isfinite(offset.matrix).all():
        raise TCPOffsetError(f"{label} on {info.tcp_frame.name()!r} is nonfinite")
    # An orthogonal transform may still reflect the tool. Inspect the resolved
    # linear block, including offsets supplied by the environment's callbacks.
    if determinant(offset.linear) <= 0:
        raise TCPOffsetError(f"{label} on {info.tcp_frame.name()!r} must be right-handed")
    return offset, name
