"""Repair of a tiled STL (to2cad.tiles): python -m to2cad.testbed.repair_tiles in.stl out.stl"""
import os
import sys

import trimesh

from to2cad.exact.tiles import repair_tiles                 # noqa: E402

if __name__ == "__main__":
    repair_tiles(trimesh.load(sys.argv[1])).export(sys.argv[2])
