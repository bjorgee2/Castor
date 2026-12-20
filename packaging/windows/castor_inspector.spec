# PyInstaller spec for Castor Inspector (Windows).  Build from the repository root:
#     pyinstaller packaging/windows/castor_inspector.spec
import os

root = os.path.abspath(os.path.join(SPECPATH, "..", ".."))
icon = os.path.join(SPECPATH, "inspector.ico")

a = Analysis(
    [os.path.join(SPECPATH, "inspector_main.py")],
    pathex=[root],
    datas=[(os.path.join(root, "castor_inspector", "gui", "icon.svg"), "castor_inspector/gui")],
    hiddenimports=["serial.tools.list_ports", "PySide6.QtSvg"],
    excludes=["tkinter", "matplotlib", "PySide6.QtWebEngineCore", "PySide6.QtWebEngineWidgets",
              "PySide6.Qt3DCore", "PySide6.QtQuick", "PySide6.QtQml", "PySide6.QtCharts",
              "PySide6.QtDataVisualization", "PySide6.QtMultimedia", "PySide6.QtPdf"],
    noarchive=False,
)
pyz = PYZ(a.pure)
exe = EXE(
    pyz, a.scripts, [],
    exclude_binaries=True,
    name="CastorInspector",
    console=False,
    icon=icon if os.path.exists(icon) else None,
)
coll = COLLECT(exe, a.binaries, a.datas, name="CastorInspector")
