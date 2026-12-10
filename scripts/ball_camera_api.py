#!/usr/bin/env python3
"""Run directly from a checkout, without colcon or ROS."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'packages'/'robom1_mono_chase'))
from robom1_mono_chase.camera_api import main

if __name__ == '__main__':
    main()
