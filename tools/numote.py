import os
import sys
from pathlib import Path

APP = Path(__file__).resolve().parent / "utility" / "numote" / "app.py"


def register(command):
    command.description = "Launch NUmote, the web UI for remotely driving a Booster robot"


def run(**kwargs):
    # ./b runs tools inside its own asyncio event loop, and NiceGUI's ui.run() needs to start its own,
    # so replace this process with a fresh interpreter running the app, keeping ./b's import paths.
    env = dict(os.environ, PYTHONPATH=os.pathsep.join(p for p in sys.path if p))
    os.execve(sys.executable, [sys.executable, str(APP)], env)
