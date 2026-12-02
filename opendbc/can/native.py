"""KOVA kova_cpu50impl_1202: optional C (Cython) loops for CANParser.update and CANPacker.pack, chosen once per process.

can_native_pyx.so is built by scons (opendbc/can/SConscript). Without it, or with KOVA_CAN_NATIVE=0, the Python code in
parser.py / packer.py runs. Both give the same values, counters, checksums and bytes (tests/test_can_native.py).
"""
import os

update = pack = None
IMPORT_ERROR = ""
if os.environ.get("KOVA_CAN_NATIVE", "1") != "0":
  try:
    from opendbc.can.can_native_pyx import update as update, pack as pack
  except ImportError as e:
    IMPORT_ERROR = str(e)

BACKEND = "cython" if update is not None else "python"
