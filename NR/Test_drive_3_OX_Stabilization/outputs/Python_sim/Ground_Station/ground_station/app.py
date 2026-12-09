"""Ground Station composition root and process entry point."""
from __future__ import annotations

from .ui.main_window import main as _run_window


def main(argv=None):
    """Construct the Ground Station window and run its event loop."""
    return _run_window(argv)


if __name__ == "__main__":
    main()
