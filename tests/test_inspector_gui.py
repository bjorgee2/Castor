"""GUI smoke test (offscreen): every tab renders with live data."""
import os
import time
from pathlib import Path

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
QtWidgets = pytest.importorskip("PySide6.QtWidgets")

DATA = Path(__file__).parent / "data"


def test_all_tabs_render(tmp_path, monkeypatch):
    monkeypatch.setenv("APPDATA", str(tmp_path))
    from castor_inspector.engine import Engine
    from castor_inspector.gui.app import MainWindow, build_report
    from castor_inspector.links import LinkConfig
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    eng = Engine()
    w = MainWindow(eng)
    try:
        w.base_panel.editor.set_config(LinkConfig(kind="file", path=str(DATA / "testglo.rtcm3"), date="2009-12-19"))
        w.base_panel.toggle()
        end = time.time() + 20
        while time.time() < end:
            app.processEvents()
            w.refresh()
            if w.last["sessions"].get("base", {}).get("state") == "finished":
                break
            time.sleep(0.05)
        assert w.last["sessions"]["base"]["state"] == "finished"
        for i in range(w.tabs.count()):
            w.tabs.setCurrentIndex(i)
            w.refresh()
            app.processEvents()
            assert not w.grab().isNull()
        assert w.msg_table.rowCount() == 5 and w.sig_table.rowCount() > 20
        assert "1004" in w.msg_table.item(0, 0).text()
        html = build_report(w.last)
        assert "Castor Inspector report" in html and "1012" in html
        w.save_settings()
        assert (tmp_path / "CastorInspector" / "settings.json").exists()
    finally:
        w.timer.stop()
        eng.shutdown()
