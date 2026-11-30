#include <QApplication>
#include <QMainWindow>
#include <QWidget>
#include <QPushButton>
#include <QCheckBox>
#include <QComboBox>
#include <QLabel>
#include <QFrame>
#include <QTabWidget>
#include <QTextEdit>
#include <QFileDialog>
#include <QMessageBox>
#include <QPainter>
#include <QPolygonF>
#include <QWheelEvent>
#include <QColor>
#include <QString>
#include <QStringList>
#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QStyleFactory>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

// ============================================================================
// 1. ВЫЧИСЛИТЕЛЬНОЕ ЯДРО ОТСЕЧЕНИЯ (ClippingEngine)
// ============================================================================

struct PointD {
    double x = 0.0;
    double y = 0.0;
};

struct RectD {
    double xmin = 3.0;
    double ymin = 2.0;
    double xmax = 9.0;
    double ymax = 8.0;
};

struct SegmentD {
    double x0 = 0.0;
    double y0 = 0.0;
    double x1 = 0.0;
    double y1 = 0.0;
};

enum class ClipStatus {
    TriviallyAccepted, // Полностью видим (code0 | code1 == 0)
    ClippedAccepted,   // Частично видим после отсечения
    TriviallyRejected  // Полностью невидим (отброшен)
};

struct ClippedSegmentInfo {
    SegmentD original;
    SegmentD clipped;
    int code0 = 0;
    int code1 = 0;
    ClipStatus status = ClipStatus::TriviallyRejected;
};

struct SceneData {
    RectD window{3.0, 2.0, 9.0, 8.0};
    std::vector<SegmentD> segments;
    std::vector<PointD> polygon;
};

class ClippingEngine {
public:
    static constexpr int LEFT   = 1; // 0001
    static constexpr int RIGHT  = 2; // 0010
    static constexpr int BOTTOM = 4; // 0100
    static constexpr int TOP    = 8; // 1000

    static int computeOutcode(double x, double y, const RectD& w) {
        int code = 0;
        if (x < w.xmin) code |= LEFT;
        if (x > w.xmax) code |= RIGHT;
        if (y < w.ymin) code |= BOTTOM;
        if (y > w.ymax) code |= TOP;
        return code;
    }

    static QString outcodeToBin(int code) {
        QString s;
        s += (code & TOP)    ? '1' : '0';
        s += (code & BOTTOM) ? '1' : '0';
        s += (code & RIGHT)  ? '1' : '0';
        s += (code & LEFT)   ? '1' : '0';
        return s;
    }

    static ClippedSegmentInfo clipSegmentCohenSutherland(const SegmentD& inputSeg, const RectD& w) {
        ClippedSegmentInfo info;
        info.original = inputSeg;
        info.clipped = inputSeg;

        int c0 = computeOutcode(inputSeg.x0, inputSeg.y0, w);
        int c1 = computeOutcode(inputSeg.x1, inputSeg.y1, w);
        info.code0 = c0;
        info.code1 = c1;

        if ((c0 | c1) == 0) {
            info.status = ClipStatus::TriviallyAccepted;
            return info;
        }
        if ((c0 & c1) != 0) {
            info.status = ClipStatus::TriviallyRejected;
            return info;
        }

        SegmentD seg = inputSeg;
        while (true) {
            if ((c0 | c1) == 0) {
                info.clipped = seg;
                info.status = ClipStatus::ClippedAccepted;
                return info;
            }
            if ((c0 & c1) != 0) {
                info.status = ClipStatus::TriviallyRejected;
                return info;
            }

            int outCode = (c0 != 0) ? c0 : c1;
            double x = 0.0;
            double y = 0.0;

            if (outCode & TOP) {
                double dy = seg.y1 - seg.y0;
                x = (std::abs(dy) > 1e-12)
                        ? seg.x0 + (seg.x1 - seg.x0) * (w.ymax - seg.y0) / dy
                        : seg.x0;
                y = w.ymax;
            } else if (outCode & BOTTOM) {
                double dy = seg.y1 - seg.y0;
                x = (std::abs(dy) > 1e-12)
                        ? seg.x0 + (seg.x1 - seg.x0) * (w.ymin - seg.y0) / dy
                        : seg.x0;
                y = w.ymin;
            } else if (outCode & RIGHT) {
                double dx = seg.x1 - seg.x0;
                y = (std::abs(dx) > 1e-12)
                        ? seg.y0 + (seg.y1 - seg.y0) * (w.xmax - seg.x0) / dx
                        : seg.y0;
                x = w.xmax;
            } else if (outCode & LEFT) {
                double dx = seg.x1 - seg.x0;
                y = (std::abs(dx) > 1e-12)
                        ? seg.y0 + (seg.y1 - seg.y0) * (w.xmin - seg.x0) / dx
                        : seg.y0;
                x = w.xmin;
            }

            if (outCode == c0) {
                seg.x0 = x;
                seg.y0 = y;
                c0 = computeOutcode(x, y, w);
            } else {
                seg.x1 = x;
                seg.y1 = y;
                c1 = computeOutcode(x, y, w);
            }
        }
    }

    static std::vector<PointD> clipPolygonSutherlandHodgman(const std::vector<PointD>& poly, const RectD& w) {
        if (poly.size() < 3) return {};

        enum Edge { EdgeLeft, EdgeRight, EdgeBottom, EdgeTop };

        auto inside = [&](const PointD& p, Edge e) -> bool {
            switch (e) {
                case EdgeLeft:   return p.x >= w.xmin;
                case EdgeRight:  return p.x <= w.xmax;
                case EdgeBottom: return p.y >= w.ymin;
                case EdgeTop:    return p.y <= w.ymax;
            }
            return false;
        };

        auto intersect = [&](const PointD& s, const PointD& ePt, Edge edge) -> PointD {
            double dx = ePt.x - s.x;
            double dy = ePt.y - s.y;
            switch (edge) {
                case EdgeLeft: {
                    double t = (std::abs(dx) > 1e-12) ? (w.xmin - s.x) / dx : 0.0;
                    return { w.xmin, s.y + t * dy };
                }
                case EdgeRight: {
                    double t = (std::abs(dx) > 1e-12) ? (w.xmax - s.x) / dx : 0.0;
                    return { w.xmax, s.y + t * dy };
                }
                case EdgeBottom: {
                    double t = (std::abs(dy) > 1e-12) ? (w.ymin - s.y) / dy : 0.0;
                    return { s.x + t * dx, w.ymin };
                }
                case EdgeTop: {
                    double t = (std::abs(dy) > 1e-12) ? (w.ymax - s.y) / dy : 0.0;
                    return { s.x + t * dx, w.ymax };
                }
            }
            return s;
        };

        std::vector<PointD> output = poly;
        const Edge edges[4] = { EdgeLeft, EdgeRight, EdgeBottom, EdgeTop };

        for (Edge edge : edges) {
            std::vector<PointD> input = std::move(output);
            output.clear();
            if (input.empty()) break;

            PointD s = input.back();
            for (const PointD& ePt : input) {
                bool sIn = inside(s, edge);
                bool eIn = inside(ePt, edge);

                if (sIn && eIn) {
                    output.push_back(ePt);
                } else if (sIn && !eIn) {
                    output.push_back(intersect(s, ePt, edge));
                } else if (!sIn && eIn) {
                    output.push_back(intersect(s, ePt, edge));
                    output.push_back(ePt);
                }
                s = ePt;
            }
        }
        return output;
    }

    static bool verifyInvariant(const std::vector<ClippedSegmentInfo>& segs,
                                const std::vector<PointD>& clippedPoly,
                                const RectD& w) {
        constexpr double eps = 1e-6;
        auto inBounds = [&](double x, double y) {
            return x >= w.xmin - eps && x <= w.xmax + eps &&
                   y >= w.ymin - eps && y <= w.ymax + eps;
        };

        for (const auto& s : segs) {
            if (s.status != ClipStatus::TriviallyRejected) {
                if (!inBounds(s.clipped.x0, s.clipped.y0) ||
                    !inBounds(s.clipped.x1, s.clipped.y1)) {
                    return false;
                }
            }
        }
        for (const auto& pt : clippedPoly) {
            if (!inBounds(pt.x, pt.y)) return false;
        }
        return true;
    }

    // Загрузка входного текстового файла по формату лабораторной работы № 5:
    // n
    // x1_1 y1_1 x2_1 y2_1
    // ...
    // xmin ymin xmax ymax
    // [опционально: m и m вершин многоугольника]
    static bool loadFromFile(const QString& filePath, SceneData& outScene, QString& errMsg) {
        std::ifstream in(filePath.toStdWString());
        if (!in.is_open()) {
            errMsg = "Не удалось открыть входной файл.";
            return false;
        }

        int n = 0;
        if (!(in >> n) || n < 0 || n > 100000) {
            errMsg = "Некорректное число отрезков n в первой строке файла.";
            return false;
        }

        SceneData data;
        data.segments.reserve(static_cast<size_t>(n));
        for (int i = 0; i < n; ++i) {
            SegmentD s;
            if (!(in >> s.x0 >> s.y0 >> s.x1 >> s.y1)) {
                errMsg = QString("Ошибка чтения координат отрезка №%1.").arg(i + 1);
                return false;
            }
            data.segments.push_back(s);
        }

        if (!(in >> data.window.xmin >> data.window.ymin >> data.window.xmax >> data.window.ymax)) {
            errMsg = "Не удалось прочитать координаты отсекающего окна (Xmin Ymin Xmax Ymax).";
            return false;
        }

        if (data.window.xmin > data.window.xmax) std::swap(data.window.xmin, data.window.xmax);
        if (data.window.ymin > data.window.ymax) std::swap(data.window.ymin, data.window.ymax);

        // Опционально: чтение многоугольника (если в файле указано число вершин m >= 3)
        int m = 0;
        if (in >> m && m >= 3 && m <= 10000) {
            data.polygon.reserve(static_cast<size_t>(m));
            for (int j = 0; j < m; ++j) {
                PointD pt;
                if (!(in >> pt.x >> pt.y)) {
                    data.polygon.clear();
                    break;
                }
                data.polygon.push_back(pt);
            }
        }

        // Если многоугольник не задан в файле, строим демонстрационный 5-угольник относительно окна
        if (data.polygon.empty()) {
            double cx = 0.5 * (data.window.xmin + data.window.xmax);
            double cy = 0.5 * (data.window.ymin + data.window.ymax);
            double rx = 0.75 * (data.window.xmax - data.window.xmin);
            double ry = 0.75 * (data.window.ymax - data.window.ymin);
            data.polygon = {
                { cx - rx,        cy - 0.2 * ry },
                { cx - 0.8 * rx,  cy - 0.85 * ry },
                { cx + 0.35 * rx, cy - 0.95 * ry },
                { cx + rx,        cy + 0.15 * ry },
                { cx,             cy + ry }
            };
        }

        outScene = std::move(data);
        return true;
    }

    static SceneData makePresetScene(int presetIdx) {
        SceneData scene;
        scene.window = { 3.0, 2.0, 9.0, 8.0 };

        if (presetIdx == 0) {
            // Базовый набор из отчета (4 отрезка + 5-угольник, окно [3..9] x [2..8])
            scene.segments = {
                { 1.0, 4.0, 11.0, 6.5 }, // Пересекает LEFT и RIGHT
                { 4.5, 3.5,  7.5, 6.5 }, // Полностью видим
                { 0.5, 8.5,  2.5, 9.5 }, // Полностью невидим (TOP | LEFT)
                { 5.0, 0.5, 10.5, 9.5 }  // Пересекает BOTTOM и TOP
            };
            scene.polygon = {
                { 1.5, 4.0 },
                { 2.2, 1.5 },
                { 7.5, 0.8 },
                { 10.8, 5.5 },
                { 6.0, 9.5 }
            };
        } else if (presetIdx == 1) {
            // Горизонтальные, вертикальные и граничные отрезки (проверка dx=0 и dy=0)
            scene.segments = {
                { 1.0, 5.0, 11.0, 5.0 }, // Горизонтальный
                { 6.0, 0.5,  6.0, 9.5 }, // Вертикальный
                { 3.0, 2.0,  9.0, 8.0 }, // Диагональ ровно по углам окна
                { 1.0, 2.0, 10.0, 2.0 }, // Лежит на нижней границе окна
                { 9.0, 1.0,  9.0, 9.0 }  // Лежит на правой границе окна
            };
            scene.polygon = {
                { 2.0, 3.0 },
                { 10.0, 3.0 },
                { 10.0, 7.0 },
                { 2.0, 7.0 }
            };
        } else {
            // Стресс-тест: 500 случайных отрезков в диапазоне [-20..20]
            scene.window = { -8.0, -6.0, 10.0, 9.0 };
            uint32_t seed = 2026u;
            auto nextCoord = [&seed]() -> double {
                seed = seed * 1664525u + 1013904223u;
                double u = static_cast<double>(seed & 0xFFFFFFu) / static_cast<double>(0x1000000u);
                return -20.0 + u * 40.0;
            };
            scene.segments.reserve(500);
            for (int i = 0; i < 500; ++i) {
                scene.segments.push_back({ nextCoord(), nextCoord(), nextCoord(), nextCoord() });
            }
            scene.polygon = {
                { -12.0, -2.0 },
                {  -4.0, -11.0 },
                {  13.0, -8.0 },
                {  15.0,  5.0 },
                {   1.0,  13.0 }
            };
        }
        return scene;
    }
};

// ============================================================================
// 2. ХОЛСТ СИСТЕМЫ КООРДИНАТ И ВИЗУАЛИЗАЦИИ ОТСЕЧЕНИЯ (ClippingCanvas)
// ============================================================================

class ClippingCanvas final : public QWidget {
    Q_OBJECT
public:
    explicit ClippingCanvas(QWidget* parent = nullptr)
        : QWidget(parent) {
        setMinimumSize(620, 480);
    }

    void setData(const SceneData& scene,
                 const std::vector<ClippedSegmentInfo>& clippedSegs,
                 const std::vector<PointD>& clippedPoly) {
        m_scene = scene;
        m_clippedSegs = clippedSegs;
        m_clippedPoly = clippedPoly;
        fitToScene();
        update();
    }

    void setDisplayOptions(bool showSegs, bool showPoly, bool showRejected, bool showCodes, bool showGrid) {
        m_showSegs = showSegs;
        m_showPoly = showPoly;
        m_showRejected = showRejected;
        m_showCodes = showCodes;
        m_showGrid = showGrid;
        update();
    }

    double pixelsPerUnit() const { return m_scale; }

    void zoomBy(double factor) {
        m_scale = std::clamp(m_scale * factor, 4.0, 140.0);
        update();
        emit scaleChanged(m_scale);
    }

    void fitToScene() {
        double minX = m_scene.window.xmin;
        double maxX = m_scene.window.xmax;
        double minY = m_scene.window.ymin;
        double maxY = m_scene.window.ymax;

        for (const auto& s : m_scene.segments) {
            minX = std::min({minX, s.x0, s.x1});
            maxX = std::max({maxX, s.x0, s.x1});
            minY = std::min({minY, s.y0, s.y1});
            maxY = std::max({maxY, s.y0, s.y1});
        }
        for (const auto& p : m_scene.polygon) {
            minX = std::min(minX, p.x);
            maxX = std::max(maxX, p.x);
            minY = std::min(minY, p.y);
            maxY = std::max(maxY, p.y);
        }

        // Включаем начало координат (0, 0) при близких значениях
        minX = std::min(minX, 0.0);
        minY = std::min(minY, 0.0);

        double spanX = std::max(2.0, (maxX - minX) * 1.15);
        double spanY = std::max(2.0, (maxY - minY) * 1.15);

        double availW = std::max(120.0, static_cast<double>(width() - 90));
        double availH = std::max(120.0, static_cast<double>(height() - 90));

        m_scale = std::clamp(std::min(availW / spanX, availH / spanY), 6.0, 110.0);
        m_centerWorldX = 0.5 * (minX + maxX);
        m_centerWorldY = 0.5 * (minY + maxY);
        emit scaleChanged(m_scale);
    }

signals:
    void scaleChanged(double newScale);

protected:
    void resizeEvent(QResizeEvent* event) override {
        QWidget::resizeEvent(event);
        fitToScene();
    }

    void wheelEvent(QWheelEvent* event) override {
        if (event->angleDelta().y() > 0) zoomBy(1.15);
        else if (event->angleDelta().y() < 0) zoomBy(1.0 / 1.15);
        event->accept();
    }

    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing, true);

        p.fillRect(rect(), QColor("#1E1F22"));

        int padLeft = 52;
        int padRight = 22;
        int padTop = 34;
        int padBottom = 42;
        QRect plotRect(padLeft, padTop,
                       std::max(60, width() - padLeft - padRight),
                       std::max(60, height() - padTop - padBottom));

        p.fillRect(plotRect, QColor("#25272B"));

        auto toScreen = [&](double wx, double wy) -> QPointF {
            double sx = plotRect.center().x() + (wx - m_centerWorldX) * m_scale;
            double sy = plotRect.center().y() - (wy - m_centerWorldY) * m_scale;
            return QPointF(sx, sy);
        };

        auto toWorldX = [&](double sx) -> double {
            return m_centerWorldX + (sx - plotRect.center().x()) / m_scale;
        };

        auto toWorldY = [&](double sy) -> double {
            return m_centerWorldY - (sy - plotRect.center().y()) / m_scale;
        };

        double wMinX = toWorldX(plotRect.left());
        double wMaxX = toWorldX(plotRect.right());
        double wMinY = toWorldY(plotRect.bottom());
        double wMaxY = toWorldY(plotRect.top());

        // Шаг делений координатной сетки в зависимости от масштаба
        double step = 1.0;
        if (m_scale < 10.0) step = 5.0;
        else if (m_scale < 20.0) step = 2.0;
        else if (m_scale > 70.0) step = 0.5;

        QFont f = font();
        f.setPointSize(8);
        p.setFont(f);

        if (m_showGrid) {
            double startX = std::floor(wMinX / step) * step;
            for (double gx = startX; gx <= wMaxX + step * 0.1; gx += step) {
                QPointF pt = toScreen(gx, 0.0);
                if (pt.x() < plotRect.left() - 1 || pt.x() > plotRect.right() + 1) continue;

                bool isAxis = std::abs(gx) < 1e-6;
                p.setPen(QPen(QColor(isAxis ? "#8E949E" : "#34373D"), isAxis ? 1.5 : 1.0));
                p.drawLine(QPointF(pt.x(), plotRect.top()), QPointF(pt.x(), plotRect.bottom()));

                p.setPen(QColor("#B4B8BF"));
                p.drawText(QRectF(pt.x() - 22, plotRect.bottom() + 4, 44, 16),
                           Qt::AlignCenter, QString::number(gx, 'g', 4));
            }

            double startY = std::floor(wMinY / step) * step;
            for (double gy = startY; gy <= wMaxY + step * 0.1; gy += step) {
                QPointF pt = toScreen(0.0, gy);
                if (pt.y() < plotRect.top() - 1 || pt.y() > plotRect.bottom() + 1) continue;

                bool isAxis = std::abs(gy) < 1e-6;
                p.setPen(QPen(QColor(isAxis ? "#8E949E" : "#34373D"), isAxis ? 1.5 : 1.0));
                p.drawLine(QPointF(plotRect.left(), pt.y()), QPointF(plotRect.right(), pt.y()));

                p.setPen(QColor("#B4B8BF"));
                p.drawText(QRectF(4, pt.y() - 9, padLeft - 10, 18),
                           Qt::AlignRight | Qt::AlignVCenter, QString::number(gy, 'g', 4));
            }
        }

        p.save();
        p.setClipRect(plotRect);

        // 1. Отсекающее окно (синий)
        QPointF winTL = toScreen(m_scene.window.xmin, m_scene.window.ymax);
        QPointF winBR = toScreen(m_scene.window.xmax, m_scene.window.ymin);
        QRectF winRect(winTL, winBR);

        p.fillRect(winRect, QColor(53, 116, 240, 28));
        p.setPen(QPen(QColor("#3574F0"), 2.2));
        p.drawRect(winRect);

        p.setPen(QColor("#6EA8FE"));
        p.drawText(winRect.bottomLeft() + QPointF(6, -6),
                   QString("Xmin=%1, Ymin=%2").arg(m_scene.window.xmin).arg(m_scene.window.ymin));
        p.drawText(winRect.topLeft() + QPointF(6, 14),
                   QString("Xmax=%1, Ymax=%2").arg(m_scene.window.xmax).arg(m_scene.window.ymax));

        // 2. Многоугольник (исходный пунктир + отсеченный зеленый)
        if (m_showPoly && m_scene.polygon.size() >= 3) {
            if (m_showRejected) {
                QPolygonF origPoly;
                for (const auto& pt : m_scene.polygon) origPoly << toScreen(pt.x, pt.y);
                p.setPen(QPen(QColor("#8E96A4"), 1.6, Qt::DashLine));
                p.setBrush(Qt::NoBrush);
                p.drawPolygon(origPoly);
            }

            if (m_clippedPoly.size() >= 3) {
                QPolygonF visPoly;
                for (const auto& pt : m_clippedPoly) visPoly << toScreen(pt.x, pt.y);
                p.setPen(QPen(QColor("#2ECC71"), 2.2));
                p.setBrush(QColor(46, 204, 113, 85));
                p.drawPolygon(visPoly);
            }
        }

        // 3. Отрезки (исходные серым пунктиром + видимые части ярко-красным)
        if (m_showSegs) {
            for (const auto& item : m_clippedSegs) {
                QPointF a = toScreen(item.original.x0, item.original.y0);
                QPointF b = toScreen(item.original.x1, item.original.y1);

                if (m_showRejected) {
                    p.setPen(QPen(QColor("#8E96A4"), 1.4, Qt::DashLine));
                    p.drawLine(a, b);
                }

                if (item.status != ClipStatus::TriviallyRejected) {
                    QPointF ca = toScreen(item.clipped.x0, item.clipped.y0);
                    QPointF cb = toScreen(item.clipped.x1, item.clipped.y1);
                    p.setPen(QPen(QColor("#FF4D4F"), 2.8));
                    p.drawLine(ca, cb);

                    if (m_clippedSegs.size() <= 40) {
                        p.setBrush(QColor("#FF4D4F"));
                        p.setPen(QPen(Qt::white, 1));
                        p.drawEllipse(ca, 3.5, 3.5);
                        p.drawEllipse(cb, 3.5, 3.5);
                    }
                }

                if (m_showCodes && m_clippedSegs.size() <= 30) {
                    p.setPen(QColor("#F39C12"));
                    p.drawText(a + QPointF(4, -4), ClippingEngine::outcodeToBin(item.code0));
                    p.drawText(b + QPointF(4, -4), ClippingEngine::outcodeToBin(item.code1));
                }
            }
        }

        p.restore();

        // Рамка графика и подписи осей
        p.setPen(QPen(QColor("#5A5E63"), 1.2));
        p.setBrush(Qt::NoBrush);
        p.drawRect(plotRect);

        QFont titleFont = font();
        titleFont.setPointSize(10);
        titleFont.setBold(true);
        p.setFont(titleFont);
        p.setPen(QColor("#DFE1E5"));
        p.drawText(QRect(padLeft, 6, plotRect.width(), 22), Qt::AlignCenter,
                   "Отсекающее окно (синий), исходные примитивы (пунктир), видимые части (красный/зеленый)");

        QFont axisFont = font();
        axisFont.setPointSize(9);
        axisFont.setBold(true);
        p.setFont(axisFont);
        p.drawText(QRect(padLeft, height() - 18, plotRect.width(), 16), Qt::AlignCenter,
                   QString("Ось X (масштаб сетки: %1 px/ед.)").arg(m_scale, 0, 'f', 1));

        p.save();
        p.translate(14, plotRect.center().y());
        p.rotate(-90);
        p.drawText(QRect(-120, -10, 240, 20), Qt::AlignCenter,
                   QString("Ось Y (масштаб сетки: %1 px/ед.)").arg(m_scale, 0, 'f', 1));
        p.restore();
    }

private:
    SceneData m_scene;
    std::vector<ClippedSegmentInfo> m_clippedSegs;
    std::vector<PointD> m_clippedPoly;

    double m_scale = 36.0;
    double m_centerWorldX = 6.0;
    double m_centerWorldY = 5.0;

    bool m_showSegs = true;
    bool m_showPoly = true;
    bool m_showRejected = true;
    bool m_showCodes = false;
    bool m_showGrid = true;
};

// ============================================================================
// 3. ГЛАВНОЕ ОКНО ПРИЛОЖЕНИЯ (MainWindow)
// ============================================================================

class MainWindow final : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(QWidget* parent = nullptr)
        : QMainWindow(parent) {
        setWindowTitle("ClippingStudio v1.4 [C++17 / Qt 6.5] — Лабораторная работа № 5");
        resize(1260, 760);

        applyDarkTheme();
        setupUi();

        m_scene = ClippingEngine::makePresetScene(0);
        executeClipping();
    }

private slots:
    void onLoadFile() {
        QString file = QFileDialog::getOpenFileName(
            this,
            "Открыть входной текстовый файл (n, отрезки, окно Xmin Ymin Xmax Ymax)",
            QString(),
            "Текстовые файлы (*.txt);;Все файлы (*.*)"
        );
        if (file.isEmpty()) return;

        SceneData loaded;
        QString err;
        if (!ClippingEngine::loadFromFile(file, loaded, err)) {
            QMessageBox::warning(this, "Ошибка формата входного файла", err);
            return;
        }
        m_scene = std::move(loaded);
        m_journalLabel->setText("Загружен файл: " + QDir::toNativeSeparators(file));
        executeClipping();
    }

    void onPresetChanged(int idx) {
        m_scene = ClippingEngine::makePresetScene(idx);
        executeClipping();
    }

    void onDisplayToggled() {
        m_canvas->setDisplayOptions(
            m_chkCohen->isChecked(),
            m_chkSutherland->isChecked(),
            m_chkShowRejected->isChecked(),
            m_chkShowCodes->isChecked(),
            m_chkShowGrid->isChecked()
        );
    }

    void executeClipping() {
        auto t0 = std::chrono::high_resolution_clock::now();

        std::vector<ClippedSegmentInfo> clippedSegs;
        clippedSegs.reserve(m_scene.segments.size());

        int fullVis = 0;
        int partVis = 0;
        int rejected = 0;

        for (const auto& s : m_scene.segments) {
            ClippedSegmentInfo info = ClippingEngine::clipSegmentCohenSutherland(s, m_scene.window);
            if (info.status == ClipStatus::TriviallyAccepted) ++fullVis;
            else if (info.status == ClipStatus::ClippedAccepted) ++partVis;
            else ++rejected;
            clippedSegs.push_back(info);
        }

        std::vector<PointD> clippedPoly =
            ClippingEngine::clipPolygonSutherlandHodgman(m_scene.polygon, m_scene.window);

        auto t1 = std::chrono::high_resolution_clock::now();
        double singleMs = std::chrono::duration<double, std::milli>(t1 - t0).count();

        // Замер времени на 1000 итераций (для сопоставления с таблицей из отчета)
        auto tb0 = std::chrono::high_resolution_clock::now();
        volatile size_t sink = 0;
        for (int iter = 0; iter < 1000; ++iter) {
            for (const auto& s : m_scene.segments) {
                auto r = ClippingEngine::clipSegmentCohenSutherland(s, m_scene.window);
                if (r.status != ClipStatus::TriviallyRejected) ++sink;
            }
            auto rp = ClippingEngine::clipPolygonSutherlandHodgman(m_scene.polygon, m_scene.window);
            sink += rp.size();
        }
        auto tb1 = std::chrono::high_resolution_clock::now();
        double bench1000Ms = std::chrono::duration<double, std::milli>(tb1 - tb0).count();
        (void)sink;

        bool invariantOk = ClippingEngine::verifyInvariant(clippedSegs, clippedPoly, m_scene.window);

        m_windowInfoLabel->setText(
            QString("Окно: [Xmin=%1, Ymin=%2]..[Xmax=%3, Ymax=%4]\nЧисло отрезков в файле: n = %5")
                .arg(m_scene.window.xmin).arg(m_scene.window.ymin)
                .arg(m_scene.window.xmax).arg(m_scene.window.ymax)
                .arg(m_scene.segments.size())
        );

        m_statsLabel->setText(
            QString("Всего отрезков:      %1\n"
                    "Полностью видимых:   %2\n"
                    "Частично видимых:    %3\n"
                    "Невидимых (отброш.): %4\n"
                    "Вершин многоуг.:     %5 -> %6\n"
                    "Время (1000 итер.):  %7 мс\n"
                    "Проверка инварианта: %8")
                .arg(m_scene.segments.size())
                .arg(fullVis)
                .arg(partVis)
                .arg(rejected)
                .arg(m_scene.polygon.size()).arg(clippedPoly.size())
                .arg(bench1000Ms, 0, 'f', 2)
                .arg(invariantOk ? "OK (внутри окна)" : "Ошибка")
        );

        // Формирование протокола 4-битных кодов и точек пересечения
        QString proto;
        proto += QString("Протокол отсечения отрезков (Окно X ∈ [%1, %2], Y ∈ [%3, %4])\n")
                     .arg(m_scene.window.xmin).arg(m_scene.window.xmax)
                     .arg(m_scene.window.ymin).arg(m_scene.window.ymax);
        proto += "Маска кодов: TOP=1000(8), BOTTOM=0100(4), RIGHT=0010(2), LEFT=0001(1)\n\n";
        proto += "№  | Исходный отрезок          | Коды      | Вердикт и точки пересечения\n";
        proto += "---+---------------------------+-----------+--------------------------------------------\n";

        size_t limit = std::min<size_t>(clippedSegs.size(), 100);
        for (size_t i = 0; i < limit; ++i) {
            const auto& cs = clippedSegs[i];
            QString segStr = QString("(%1,%2)->(%3,%4)")
                                 .arg(cs.original.x0, 0, 'f', 1).arg(cs.original.y0, 0, 'f', 1)
                                 .arg(cs.original.x1, 0, 'f', 1).arg(cs.original.y1, 0, 'f', 1);
            QString codeStr = QString("%1/%2")
                                  .arg(ClippingEngine::outcodeToBin(cs.code0))
                                  .arg(ClippingEngine::outcodeToBin(cs.code1));
            QString verdict;
            if (cs.status == ClipStatus::TriviallyAccepted) {
                verdict = "Полностью видим: без изменений";
            } else if (cs.status == ClipStatus::TriviallyRejected) {
                verdict = "Тривиально отброшен (code0 & code1 != 0)";
            } else {
                verdict = QString("Частично: (%1,%2)-(%3,%4)")
                              .arg(cs.clipped.x0, 0, 'f', 2).arg(cs.clipped.y0, 0, 'f', 2)
                              .arg(cs.clipped.x1, 0, 'f', 2).arg(cs.clipped.y1, 0, 'f', 2);
            }
            proto += QString("%1 | %2 | %3 | %4\n")
                         .arg(i + 1, 2)
                         .arg(segStr.leftJustified(25, ' '))
                         .arg(codeStr)
                         .arg(verdict);
        }
        if (clippedSegs.size() > limit) {
            proto += QString("... показано первых %1 из %2 отрезков ...\n").arg(limit).arg(clippedSegs.size());
        }

        m_protocolEdit->setPlainText(proto);

        m_canvas->setData(m_scene, clippedSegs, clippedPoly);
        onDisplayToggled();

        m_journalLabel->setText(
            QString("Журнал C++ Engine: Обработано n=%1 отрезков и многоугольник (%2 -> %3 вершин) за %4 мс. Инвариант окна: %5.")
                .arg(m_scene.segments.size())
                .arg(m_scene.polygon.size()).arg(clippedPoly.size())
                .arg(singleMs, 0, 'f', 3)
                .arg(invariantOk ? "подтвержден" : "нарушен")
        );
    }

private:
    void applyDarkTheme() {
        qApp->setStyle(QStyleFactory::create("Fusion"));
        setStyleSheet(R"(
            QMainWindow, QWidget {
                background-color: #2B2D30;
                color: #DFE1E5;
                font-family: "Segoe UI", Arial, sans-serif;
                font-size: 13px;
            }
            QFrame#Card {
                background-color: #26282B;
                border: 1px solid #3C3F41;
                border-radius: 6px;
            }
            QPushButton {
                background-color: #35383D;
                color: #FFFFFF;
                border: 1px solid #4E5157;
                border-radius: 5px;
                padding: 6px 12px;
                font-weight: 600;
            }
            QPushButton:hover {
                background-color: #43474D;
            }
            QPushButton#BtnPrimary {
                background-color: #3574F0;
                border: 1px solid #4A85F6;
                padding: 8px 14px;
            }
            QPushButton#BtnPrimary:hover {
                background-color: #4682F5;
            }
            QComboBox {
                background-color: #1E1F22;
                color: #FFFFFF;
                border: 1px solid #4E5157;
                border-radius: 4px;
                padding: 5px 8px;
            }
            QTextEdit {
                background-color: #1E1F22;
                color: #D4D7DD;
                border: 1px solid #3C3F41;
                border-radius: 4px;
                font-family: "Consolas", "Courier New", monospace;
                font-size: 12px;
            }
        )");
    }

    void setupUi() {
        auto* central = new QWidget(this);
        setCentralWidget(central);

        auto* root = new QVBoxLayout(central);
        root->setContentsMargins(14, 14, 14, 14);
        root->setSpacing(12);

        auto* mainRow = new QHBoxLayout();
        mainRow->setSpacing(12);

        // Левая панель управления
        auto* leftCard = new QFrame();
        leftCard->setObjectName("Card");
        leftCard->setFixedWidth(320);
        auto* leftLayout = new QVBoxLayout(leftCard);
        leftLayout->setContentsMargins(12, 12, 12, 12);
        leftLayout->setSpacing(8);

        auto* algTitle = new QLabel("1. Алгоритмы и отображение");
        algTitle->setStyleSheet("color: #56A8F5; font-weight: bold;");

        m_chkCohen        = new QCheckBox("Коэн — Сазерленд (Отрезки)");
        m_chkSutherland   = new QCheckBox("Сазерленд — Ходжмен (Многоуг.)");
        m_chkShowRejected = new QCheckBox("Показать невидимые части (пунктир)");
        m_chkShowCodes    = new QCheckBox("Показать 4-битные коды (outcode)");
        m_chkShowGrid     = new QCheckBox("Координатная сетка и деления");

        m_chkCohen->setChecked(true);
        m_chkSutherland->setChecked(true);
        m_chkShowRejected->setChecked(true);
        m_chkShowCodes->setChecked(false);
        m_chkShowGrid->setChecked(true);

        connect(m_chkCohen,        &QCheckBox::toggled, this, &MainWindow::onDisplayToggled);
        connect(m_chkSutherland,   &QCheckBox::toggled, this, &MainWindow::onDisplayToggled);
        connect(m_chkShowRejected, &QCheckBox::toggled, this, &MainWindow::onDisplayToggled);
        connect(m_chkShowCodes,    &QCheckBox::toggled, this, &MainWindow::onDisplayToggled);
        connect(m_chkShowGrid,     &QCheckBox::toggled, this, &MainWindow::onDisplayToggled);

        auto* dataTitle = new QLabel("2. Входные данные и масштаб");
        dataTitle->setStyleSheet("color: #56A8F5; font-weight: bold;");

        auto* presetCombo = new QComboBox();
        presetCombo->addItems({
            "Пресет 1: Базовый (n=4, окно [3..9]×[2..8])",
            "Пресет 2: Осевые и диагональные (dx=0, dy=0)",
            "Пресет 3: Стресс-тест (500 случайных отрезков)"
        });
        connect(presetCombo, QOverload<int>::of(&QComboBox::currentIndexChanged),
                this, &MainWindow::onPresetChanged);

        m_windowInfoLabel = new QLabel("");
        m_windowInfoLabel->setStyleSheet("color: #DFE1E5;");

        auto* scaleRow = new QHBoxLayout();
        m_scaleLabel = new QLabel("Масштаб: [ 36.0 px/ед. ]");
        m_scaleLabel->setStyleSheet("color: #F39C12; font-weight: 600;");
        auto* btnZoomIn = new QPushButton("+");
        auto* btnZoomOut = new QPushButton("-");
        auto* btnFit = new QPushButton("Авто");
        btnZoomIn->setFixedWidth(32);
        btnZoomOut->setFixedWidth(32);
        connect(btnZoomIn,  &QPushButton::clicked, this, [this]() { m_canvas->zoomBy(1.2); });
        connect(btnZoomOut, &QPushButton::clicked, this, [this]() { m_canvas->zoomBy(1.0 / 1.2); });
        connect(btnFit,     &QPushButton::clicked, this, [this]() { m_canvas->fitToScene(); m_canvas->update(); });

        scaleRow->addWidget(m_scaleLabel);
        scaleRow->addStretch(1);
        scaleRow->addWidget(btnZoomIn);
        scaleRow->addWidget(btnZoomOut);
        scaleRow->addWidget(btnFit);

        auto* btnLoadFile = new QPushButton("Загрузить файл / Выполнить отсечение");
        btnLoadFile->setObjectName("BtnPrimary");
        connect(btnLoadFile, &QPushButton::clicked, this, &MainWindow::onLoadFile);

        auto* statsCard = new QFrame();
        statsCard->setStyleSheet("background-color: #1E1F22; border: 1px solid #3C3F41; border-radius: 4px;");
        auto* stLayout = new QVBoxLayout(statsCard);
        stLayout->setContentsMargins(8, 8, 8, 8);
        auto* stTitle = new QLabel("Результаты отсечения (C++17):");
        stTitle->setStyleSheet("color: #F39C12; font-weight: bold; border: none;");
        m_statsLabel = new QLabel("");
        m_statsLabel->setStyleSheet("font-family: Consolas, monospace; font-size: 11px; border: none;");
        stLayout->addWidget(stTitle);
        stLayout->addWidget(m_statsLabel);

        leftLayout->addWidget(algTitle);
        leftLayout->addWidget(m_chkCohen);
        leftLayout->addWidget(m_chkSutherland);
        leftLayout->addWidget(m_chkShowRejected);
        leftLayout->addWidget(m_chkShowCodes);
        leftLayout->addWidget(m_chkShowGrid);
        leftLayout->addWidget(dataTitle);
        leftLayout->addWidget(presetCombo);
        leftLayout->addWidget(m_windowInfoLabel);
        leftLayout->addLayout(scaleRow);
        leftLayout->addWidget(btnLoadFile);
        leftLayout->addWidget(statsCard, 1);

        // Правая область: вкладки графика и протокола 4-битных кодов
        auto* tabs = new QTabWidget();

        m_canvas = new ClippingCanvas();
        connect(m_canvas, &ClippingCanvas::scaleChanged, this, [this](double s) {
            m_scaleLabel->setText(QString("Масштаб: [ %1 px/ед. ]").arg(s, 0, 'f', 1));
        });
        tabs->addTab(m_canvas, "Система координат и отсечение");

        m_protocolEdit = new QTextEdit();
        m_protocolEdit->setReadOnly(true);
        tabs->addTab(m_protocolEdit, "Протокол 4-битных кодов и точек пересечения");

        mainRow->addWidget(leftCard);
        mainRow->addWidget(tabs, 1);

        // Нижняя строка журнала
        auto* journalCard = new QFrame();
        journalCard->setStyleSheet("background-color: #232D26; border: 1px solid #3D6E49; border-radius: 6px;");
        auto* jLayout = new QVBoxLayout(journalCard);
        jLayout->setContentsMargins(12, 8, 12, 8);
        m_journalLabel = new QLabel("Журнал C++ Engine: Готов к работе.");
        m_journalLabel->setStyleSheet("color: #DFE1E5; border: none;");
        jLayout->addWidget(m_journalLabel);

        root->addLayout(mainRow, 1);
        root->addWidget(journalCard);
    }

    SceneData m_scene;

    QCheckBox* m_chkCohen = nullptr;
    QCheckBox* m_chkSutherland = nullptr;
    QCheckBox* m_chkShowRejected = nullptr;
    QCheckBox* m_chkShowCodes = nullptr;
    QCheckBox* m_chkShowGrid = nullptr;

    QLabel* m_windowInfoLabel = nullptr;
    QLabel* m_scaleLabel = nullptr;
    QLabel* m_statsLabel = nullptr;
    QLabel* m_journalLabel = nullptr;

    ClippingCanvas* m_canvas = nullptr;
    QTextEdit* m_protocolEdit = nullptr;
};

// ============================================================================
// 4. ТОЧКА ВХОДА
// ============================================================================

int main(int argc, char* argv[]) {
    QApplication app(argc, argv);
    MainWindow w;
    w.show();
    return app.exec();
}

#include "main.moc"