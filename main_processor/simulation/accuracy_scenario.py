"""Report 2025-robot fused/odometry accuracy and per-camera covariance consistency."""

import sys

from accuracy import CONFIG, main

if __name__ == "__main__":
    sys.exit(main(CONFIG))
