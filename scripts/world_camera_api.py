#!/usr/bin/env python3
"""Start recognition in the existing YOLO-World virtual environment."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'packages'/'robom1_mono_chase'))
from robom1_mono_chase.world_api import main

if __name__ == '__main__':
    main()
