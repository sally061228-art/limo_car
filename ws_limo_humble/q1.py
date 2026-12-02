#!/usr/bin/env python3
"""Q1 실행: A* + Elastic Band global path."""
import runpy
import sys

sys.argv = ['eband_avoid.py', '--ros-args', '-p', 'use_saved:=0', '-p', 'avoid:=0']
runpy.run_path('eband_avoid.py', run_name='__main__')
