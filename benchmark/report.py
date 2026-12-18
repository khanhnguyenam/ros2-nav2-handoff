"""Build figures and PDF offline. No ROS installation or bag access required."""
import argparse
from benchlib.plotting import render

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bundle", action="store_true", help="Also generate a ZIP archive")
    render(parser.parse_args().bundle)
