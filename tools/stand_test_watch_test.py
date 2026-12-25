#!/usr/bin/env python3
"""Host test: the trip rules of stand_test_watch.py on made-up runs. Run: python3 -I tools/stand_test_watch_test.py"""
import os
import subprocess
import sys

watcher = os.path.join(os.path.dirname(os.path.abspath(__file__)), "stand_test_watch.py")
sys.exit(subprocess.run([sys.executable, "-I", watcher, "--self-test"]).returncode)
