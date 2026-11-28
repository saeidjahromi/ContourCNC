"""Small operator icons, rasterized once; no animation or rendering timers."""
from functools import lru_cache
from PySide6 import QtCore as C, QtGui as G


@lru_cache(maxsize=24)
def control_icon(kind, color='#405967'):
    # A 2x source keeps these simple shapes sharp on Windows display scaling.
    pixmap = G.QPixmap(32, 32)
    pixmap.setDevicePixelRatio(2)
    pixmap.fill(C.Qt.transparent)
    painter = G.QPainter(pixmap)
    painter.setRenderHint(G.QPainter.Antialiasing)
    painter.setPen(G.QPen(G.QColor(color), 1.5, C.Qt.SolidLine, C.Qt.RoundCap, C.Qt.RoundJoin))
    if kind == 'play':
        painter.setBrush(G.QColor(color))
        painter.drawPolygon(G.QPolygonF([C.QPointF(5, 3), C.QPointF(12, 8), C.QPointF(5, 13)]))
    elif kind == 'pause':
        painter.setBrush(G.QColor(color))
        painter.drawRoundedRect(C.QRectF(4, 3, 2, 10), .5, .5)
        painter.drawRoundedRect(C.QRectF(10, 3, 2, 10), .5, .5)
    elif kind == 'stop':
        painter.setBrush(G.QColor(color))
        painter.drawRoundedRect(C.QRectF(3, 3, 10, 10), 1, 1)
    elif kind == 'folder':
        path = G.QPainterPath(C.QPointF(2, 5))
        for point in ((2, 3), (6, 3), (8, 5), (14, 5), (14, 13), (2, 13), (2, 5)):
            path.lineTo(*point)
        painter.drawPath(path)
    elif kind == 'generate':
        painter.drawArc(C.QRectF(3, 3, 10, 10), 40 * 16, 285 * 16)
        painter.drawPolyline(G.QPolygonF([C.QPointF(10, 2), C.QPointF(13, 4), C.QPointF(10, 6)]))
    painter.end()
    return G.QIcon(pixmap)
