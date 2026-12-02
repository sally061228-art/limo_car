#!/usr/bin/env python3
"""Q2 실행: 저장된 E-Band global path + A*/E-Band local avoidance."""
import runpy
import sys

sys.argv = ['eband_avoid.py', '--ros-args', '-p', 'use_saved:=1', '-p', 'avoid:=1']
runpy.run_path('eband_avoid.py', run_name='__main__')
