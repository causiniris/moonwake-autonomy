"""Interactive top-down views of GLIM trajectories and submap factors."""

from PyQt5.QtCore import QRectF, Qt, pyqtSignal
from PyQt5.QtGui import QColor, QPainter, QPainterPath, QPen
from PyQt5.QtWidgets import QGraphicsItem, QGraphicsScene, QGraphicsView


COLORS = {
    "odometry": "#8499b3",
    "optimized": "#086e70",
    "reference": "#a75d25",
    "adjacent": "#a5b7ca",
    "nonadjacent": "#4c83b3",
    "selected": "#b45326",
}


def pen(color, width):
    line = QPen(QColor(color))
    line.setWidthF(width)
    line.setCosmetic(True)
    return line


class Plot(QGraphicsView):
    selected = pyqtSignal(int)

    def __init__(self):
        super().__init__()
        self.setScene(QGraphicsScene(self))
        self.setBackgroundBrush(QColor("#f2f6fa"))
        self.setRenderHint(QPainter.Antialiasing)
        self.setDragMode(QGraphicsView.ScrollHandDrag)
        self.setTransformationAnchor(QGraphicsView.AnchorUnderMouse)
        self.setResizeAnchor(QGraphicsView.AnchorViewCenter)
        self.setFrameShape(QGraphicsView.NoFrame)
        self.setMinimumHeight(220)
        self._pressed = None

    def set_bounds(self, points, fit=True):
        if not points:
            self.scene().setSceneRect(QRectF(-1, -1, 2, 2))
            return
        xs, ys = zip(*((x, -y) for x, y, _ in points))
        width, height = max(xs) - min(xs), max(ys) - min(ys)
        margin = max(0.1, 0.08 * max(width, height))
        self.scene().setSceneRect(QRectF(
            min(xs) - margin, min(ys) - margin, width + 2 * margin, height + 2 * margin
        ))
        if fit:
            self.fit()

    def fit(self):
        self.resetTransform()
        self.fitInView(self.scene().sceneRect(), Qt.KeepAspectRatio)

    def wheelEvent(self, event):
        zoom = 1.18 if event.angleDelta().y() > 0 else 1 / 1.18
        if 0.001 < self.transform().m11() * zoom < 1e6:
            self.scale(zoom, zoom)
        event.accept()

    def mousePressEvent(self, event):
        self._pressed = event.pos()
        super().mousePressEvent(event)

    def mouseReleaseEvent(self, event):
        item = self.itemAt(event.pos())
        if (event.button() == Qt.LeftButton and self._pressed is not None and item
                and (event.pos() - self._pressed).manhattanLength() < 5
                and item.data(0) is not None):
            self.selected.emit(item.data(0))
        super().mouseReleaseEvent(event)
        self._pressed = None

    def marker(self, point, color, size, identifier=None):
        x, y, _ = point
        item = self.scene().addEllipse(
            -size / 2, -size / 2, size, size, pen("#ffffff", 1.1), QColor(color)
        )
        item.setPos(x, -y)
        item.setFlag(QGraphicsItem.ItemIgnoresTransformations)
        item.setZValue(3)
        if identifier is not None:
            item.setData(0, identifier)
            item.setToolTip(f"子图 {identifier}   X {x:.2f} m   Y {y:.2f} m")

    def trajectories(self, tracks, fit=True):
        self.scene().clear()
        all_points = []
        for points, color in tracks:
            if not points:
                continue
            all_points.extend(points)
            path = QPainterPath()
            path.moveTo(points[0][0], -points[0][1])
            for x, y, _ in points[1:]:
                path.lineTo(x, -y)
            self.scene().addPath(path, pen(color, 2.1))
            self.marker(points[0], color, 7)
            self.marker(points[-1], color, 11)
        self.set_bounds(all_points, fit)

    def graph(self, points, factors, minimum_gap, selected=None, fit=False):
        self.scene().clear()
        counts = {}
        for factor in factors:
            if factor.separation < minimum_gap or factor.a not in points or factor.b not in points:
                continue
            highlight = selected in (factor.a, factor.b)
            color = (COLORS["selected"] if highlight else COLORS[
                "adjacent" if factor.separation == 1 else "nonadjacent"
            ])
            line = QColor(color)
            if not highlight:
                line.setAlpha(145 if factor.separation == 1 else 75)
            a, b = points[factor.a], points[factor.b]
            item = self.scene().addLine(a[0], -a[1], b[0], -b[1], pen(line, 2 if highlight else 1))
            if highlight:
                item.setZValue(1)
            counts[factor.a] = counts.get(factor.a, 0) + 1
            counts[factor.b] = counts.get(factor.b, 0) + 1
        for identifier, point in points.items():
            color = COLORS["selected"] if identifier == selected else "#22476a"
            self.marker(point, color, 12 if identifier == selected else 8, identifier)
        if fit:
            self.set_bounds(list(points.values()))
        return counts
