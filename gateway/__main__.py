"""Compatibility entry: `python -m gateway <args>` runs `python -m backend <args>` (the package was renamed)."""
import logging
import sys

from backend.__main__ import configure_logging, main

if __name__ == '__main__':
    configure_logging()
    logging.getLogger('gateway').warning('`python -m gateway` is a deprecated alias; use `python -m backend` (same arguments)')
    sys.exit(main())
