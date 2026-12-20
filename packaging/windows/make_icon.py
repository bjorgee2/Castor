"""Render the inspector's SVG icon to a multi-size Windows .ico (needs PySide6 and Pillow)."""
import io
import sys
from pathlib import Path

from PIL import Image
from PySide6.QtCore import QBuffer, QByteArray, QIODevice, Qt
from PySide6.QtGui import QGuiApplication, QImage, QPainter
from PySide6.QtSvg import QSvgRenderer

root = Path(__file__).resolve().parents[2]
app = QGuiApplication(sys.argv)
renderer = QSvgRenderer(str(root / "castor_inspector" / "gui" / "icon.svg"))
img = QImage(256, 256, QImage.Format_ARGB32)
img.fill(Qt.transparent)
p = QPainter(img)
renderer.render(p)
p.end()
buf = QByteArray()
b = QBuffer(buf)
b.open(QIODevice.WriteOnly)
img.save(b, "PNG")
out = Path(sys.argv[1] if len(sys.argv) > 1 else root / "packaging" / "windows" / "inspector.ico")
Image.open(io.BytesIO(bytes(buf))).save(out, sizes=[(16, 16), (24, 24), (32, 32), (48, 48), (64, 64), (128, 128),
                                                    (256, 256)])
print("wrote", out)
