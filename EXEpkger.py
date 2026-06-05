import os
import shutil
import PyInstaller.__main__

APP_NAME = "TMSConfig 1.4"
ENTRY_SCRIPT = "Transformer.py"

# Clean old builds
for folder in ["build", "dist", "__pycache__"]:
    if os.path.exists(folder):
        shutil.rmtree(folder)

# PyInstaller command
PyInstaller.__main__.run([
    ENTRY_SCRIPT,

    "--name=" + APP_NAME,
    "--onefile",                 # single exe
    "--noconsole",               # remove terminal window (GUI app)
    "--clean",

    # Important for PySide6
    "--hidden-import=PySide6.QtCore",
    "--hidden-import=PySide6.QtGui",
    "--hidden-import=PySide6.QtWidgets",

    # Serial dependency
    "--hidden-import=serial",
    "--hidden-import=serial.tools.list_ports",

    # Bundle your modules explicitly (safe)
    "--hidden-import=packet_builder",
    "--hidden-import=packet_parser",
    "--hidden-import=serial_worker",

    # Reduce size slightly
    "--noupx",  # optional: avoid antivirus false positives
])

print("\n✅ EXE created in dist/")