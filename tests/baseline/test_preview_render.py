from PySide6 import QtGui as G,QtTest as T
from test_ui import qt,window


def test_stationary_status_refresh_does_not_repaint_dense_preview(window,qt,monkeypatch):
    view=window.toolpath; view.points=[(i/100,(i%200)/10,-1) for i in range(30000)]
    window.refresh(); qt.processEvents();T.QTest.qWait(30);qt.processEvents()
    paints=[]; original=view.paintEvent
    def paint(event): paints.append(1); original(event)
    monkeypatch.setattr(view,'paintEvent',paint)
    for _ in range(20): window.refresh(); qt.processEvents()
    assert paints==[]


def test_live_tool_marker_moves_without_redrawing_static_path(window):
    view=window.toolpath; view.points=[(0,0,-1),(20,0,-1),(20,20,-1)]
    target=G.QPixmap(view.size()); view.render(target); first=target.toImage()
    cached=view.path_layer()[0].cacheKey()
    view.set_position((10,0,-1),(0,0,0)); view.render(target)
    assert view.path_layer()[0].cacheKey()==cached and target.toImage()!=first


def test_path_cache_refreshes_for_new_geometry_and_every_view_change(window,monkeypatch):
    view=window.toolpath; view.points=[(0,0,0),(10,10,-1)]
    previous=view.path_layer()[0].cacheKey()
    changes=[lambda:setattr(view,'points',[(0,0,0),(20,0,-10)]),
             lambda:setattr(view,'iso',not view.iso),
             lambda:setattr(view,'zoom',2),
             lambda:view.set_position(view.machine,(10,0,0)),
             lambda:view.resize(view.width()+10,view.height()+10),
             lambda:monkeypatch.setattr(view,'devicePixelRatioF',lambda:2.)]
    for change in changes:
        change(); layer=view.path_layer()[0]
        assert layer.cacheKey()!=previous
        previous=layer.cacheKey()
    assert layer.width()==view.width()*2 and layer.height()==view.height()*2 and layer.devicePixelRatio()==2
