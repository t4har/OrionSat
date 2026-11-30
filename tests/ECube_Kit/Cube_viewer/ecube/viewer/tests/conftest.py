import os
import sys

os.environ.setdefault("MPLBACKEND", "Agg")  # no window needed for the tests
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
