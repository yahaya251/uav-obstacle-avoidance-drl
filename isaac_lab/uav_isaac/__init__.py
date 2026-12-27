"""Optional Isaac Lab navigation simulation for WIA3002."""

from pathlib import Path
import sys

PLATFORM = None


def use_qingyun():
    """Select the proxy explicitly before constructing the Kit application."""
    global PLATFORM
    if any(__name__ + "." + m in sys.modules for m in ("env_cfg", "geometry", "env")):
        raise RuntimeError("Select the vehicle in a new process before importing simulation modules")
    root = Path(__file__).resolve().parents[2] / "research/Platform"
    sys.path.insert(0, str(root))
    import platform_model
    PLATFORM = platform_model
    return PLATFORM
