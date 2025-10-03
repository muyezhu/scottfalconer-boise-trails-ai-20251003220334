#!/usr/bin/env python3
"""
Command-line tool for generating optimal routes for a single segment area.
This avoids the expensive precomputation of all Dijkstra paths.
"""

import sys
from src.trail_route_ai.segment_route_planner import main

if __name__ == "__main__":
    sys.exit(main())