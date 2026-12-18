"""Small shared settings for the integration adapters; no node is started on import.

Keep the version1 defaults and parsing semantics. Scene bounds are a test-scene
constraint, not a generic navigation rule. Read them when the caller requests
it, rather than caching the environment at import time.
"""

import os
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from rclpy.qos import QoSProfile

DEFAULT_EXPLORATION_BOUNDS = "-11.5,9.0,-2.2,9.5"


def exploration_bounds() -> list[float]:
    """Return x_min, x_max, y_min, y_max using the existing INTEGRATION_BOUNDS format.

    Intentionally retain version1 parsing/errors instead of silently clamping
    or replacing values. Each caller receives a fresh list.
    """
    return list(map(float, os.environ.get(
        "INTEGRATION_BOUNDS", DEFAULT_EXPLORATION_BOUNDS
    ).split(",")))


def latched_qos() -> "QoSProfile":
    """Create the existing depth-1 transient-local profile for each caller."""
    from rclpy.qos import DurabilityPolicy, QoSProfile

    return QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
