#!/bin/bash
# MSR Motion Planning GUI Launcher
# Double-click this file to launch the GUI

# Get the directory where this script is located
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"

# Change to the workspace directory
cd "$SCRIPT_DIR"

# Kill any existing GUI instances (except this script's process)
existing_pids=$(pgrep -f "python3 -m python_code.MotionPlanning_GUI" 2>/dev/null)
if [ -n "$existing_pids" ]; then
    echo "Closing existing GUI instance(s)..."
    echo "$existing_pids" | xargs kill 2>/dev/null
    sleep 0.5
fi

# Activate virtual environment if it exists
if [ -d "$SCRIPT_DIR/msr/bin" ]; then
    source "$SCRIPT_DIR/msr/bin/activate"
fi

# Add the workspace directory to PYTHONPATH
export PYTHONPATH="$SCRIPT_DIR:$PYTHONPATH"

# Run the GUI as a module (this ensures relative imports work correctly)
python3 -m python_code.MotionPlanning_GUI

# Keep terminal open if there's an error
if [ $? -ne 0 ]; then
    echo ""
    echo "Press Enter to exit..."
    read
fi
