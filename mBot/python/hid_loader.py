import os
import sys
from pathlib import Path

if sys.platform == "win32":
    dll_directory = Path(__file__).resolve().parent
    if hasattr(os, "add_dll_directory"):
        os.add_dll_directory(str(dll_directory))

import hid

__all__ = ["hid"]
