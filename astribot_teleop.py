#!/usr/bin/env python3
"""Standalone Mink dual-hand trajectory viewer; no ROS or Astribot SDK."""
from teleop.controllers.MINK.mink_player import main

if __name__ == "__main__":
    raise SystemExit(main())
