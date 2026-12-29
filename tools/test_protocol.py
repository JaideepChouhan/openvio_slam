"""Compatibility command for the manual Uno check. Importing it does not open USB."""
from pathlib import Path
import runpy

if __name__ == '__main__':
    probe = Path(__file__).resolve().parents[1] / 'tests/hardware/serial_protocol.py'
    runpy.run_path(str(probe), run_name='__main__')
