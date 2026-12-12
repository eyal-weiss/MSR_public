#!/usr/bin/env python3
"""
MSR Motion Planning GUI Launcher

This launcher script properly sets up the Python path to handle
relative imports in the MSR package structure.

Usage:
    python launch_gui.py

This script should be run from the MSR directory.
"""

import sys
import os

def main():
    # Add the parent directory to Python path to enable relative imports
    current_dir = os.path.dirname(os.path.abspath(__file__))
    parent_dir = os.path.dirname(current_dir)

    if parent_dir not in sys.path:
        sys.path.insert(0, parent_dir)

    # Now import and run the GUI as a module
    try:
        from python_code.MotionPlanning_GUI import main as gui_main
        gui_main()
    except ImportError as e:
        print(f"Import Error: {e}")
        print("\nTrying alternative import method...")

        # Alternative: Change to parent directory and run as module
        try:
            os.chdir(parent_dir)
            import subprocess
            subprocess.run([sys.executable, "-m", "python.MotionPlanning_GUI"])
        except Exception as e2:
            print(f"Alternative method also failed: {e2}")
            print("\nPlease ensure you're running this from the MSR directory")
            print("and that all required dependencies are installed.")
            sys.exit(1)

if __name__ == "__main__":
    main()