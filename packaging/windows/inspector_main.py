"""PyInstaller entry point for Castor Inspector."""
import multiprocessing
import sys

from castor_inspector.__main__ import main

if __name__ == "__main__":
    multiprocessing.freeze_support()
    sys.exit(main())
