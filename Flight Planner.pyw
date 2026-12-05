"""Double-click to open the Flight Planner.

Keep the flightplanner folder next to this file. Drop a KML / KMZ / SHP / GeoJSON / GPKG / CSV
file on this .pyw (or use "Open with") to start with it loaded.
"""
import os
import sys
import traceback

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
try:
    from flightplanner.app import main
    main()
except Exception:
    # A .pyw has no console, so start-up failures go to a message box.
    message = traceback.format_exc()
    try:
        import ctypes
        ctypes.windll.user32.MessageBoxW(0, message, "Flight Planner", 0x10)
    except Exception:
        print(message, file=sys.stderr)
