#include <QApplication>
#include <QMainWindow>
#include <QWidget>
#include <QPushButton>
#include <QRadioButton>
#include <QButtonGroup>
#include <QSpinBox>
#include <QLabel>
#include <QFrame>
#include <QTabWidget>
#include <QTextEdit>
#include <QPainter>
#include <QWheelEvent>
#include <QColor>
#include <QString>
#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QGridLayout>
#include <QStyleFactory>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>
#include <vector>

// ============================================================================
// 1. ВЫЧИСЛИТЕЛЬНОЕ ЯДРО РАСТЕРИЗАЦИИ (RasterEngine)
// ============================================================================

struct Point2i {
    int x = 0;
    int y = 0;
};

enum class RasterAlgorithm {
    StepByStep,
    Dda,
    BresenhamLine,
    BresenhamCircle
};

struct BenchmarkResult {
    double stepMsPer1k = 0.0;
    double ddaMsPer1k = 0.0;
    double bresLineMsPer1k = 0.0;
    double bresCircleMsPer1k = 0.0;
};

class RasterEngine {
public:
    static std::vector<Point2i> stepByStepLine(int x0, int y0, int x1, int y1) {
        std::vector<Point2i> pts;
        if (x0 == x1 && y0 == y1) {
            pts.push_back({x0, y0});
            return pts;
        }

        int dx = x1 - x0;
        int dy = y1 - y0;

        if (std::abs(dx) >= std::abs(dy)) {
            double m = static_cast<double>(dy) / static_cast<double>(dx);
            double b = static_cast<double>(y0) - m * static_cast<double>(x0);
            int stepX = (x0 <= x1) ? 1 : -1;
            pts.reserve(static_cast<size_t>(std::abs(dx) + 1));
            for (int x = x0; ; x += stepX) {
                int yPix = static_cast<int>(std::llround(m * static_cast<double>(x) + b));
                pts.push_back({x, yPix});
                if (x == x1) break;
            }
        } else {
            double invM = static_cast<double>(dx) / static_cast<double>(dy);
            double bX = static_cast<double>(x0) - invM * static_cast<double>(y0);
            int stepY = (y0 <= y1) ? 1 : -1;
            pts.reserve(static_cast<size_t>(std::abs(dy) + 1));
            for (int y = y0; ; y += stepY) {
                int xPix = static_cast<int>(std::llround(invM * static_cast<double>(y) + bX));
                pts.push_back({xPix, y});
                if (y == y1) break;
            }
        }
        return pts;
    }

    static std::vector<Point2i> ddaLine(int x0, int y0, int x1, int y1) {
        std::vector<Point2i> pts;
        int dx = x1 - x0;
        int dy = y1 - y0;
        int steps = std::max(std::abs(dx), std::abs(dy));

        if (steps == 0) {
            pts.push_back({x0, y0});
            return pts;
        }

        double xInc = static_cast<double>(dx) / static_cast<double>(steps);
        double yInc = static_cast<double>(dy) / static_cast<double>(steps);

        double xCurr = static_cast<double>(x0);
        double yCurr = static_cast<double>(y0);

        pts.reserve(static_cast<size_t>(steps + 1));
        for (int i = 0; i <= steps; ++i) {
            pts.push_back({
                static_cast<int>(std::llround(xCurr)),
                static_cast<int>(std::llround(yCurr))
            });
            xCurr += xInc;
            yCurr += yInc;
        }
        return pts;
    }

    static std::vector<Point2i> bresenhamLine(int x0, int y0, int x1, int y1) {
        std::vector<Point2i> pts;
        int dx = std::abs(x1 - x0);
        int dy = std::abs(y1 - y0);
        int sx = (x0 < x1) ? 1 : -1;
        int sy = (y0 < y1) ? 1 : -1;

        pts.reserve(static_cast<size_t>(std::max(dx, dy) + 1));

        if (dx >= dy) {
            int err = 2 * dy - dx;
            int x = x0;
            int y = y0;
            while (true) {
                pts.push_back({x, y});
                if (x == x1 && y == y1) break;
                if (err >= 0) {
                    y += sy;
                    err += 2 * (dy - dx);
                } else {
                    err += 2 * dy;
                }
                x += sx;
            }
        } else {
            int err = 2 * dx - dy;
            int x = x0;
            int y = y0;
            while (true) {
                pts.push_back({x, y});
                if (x == x1 && y == y1) break;
                if (err >= 0) {
                    x += sx;
                    err += 2 * (dx - dy);
                } else {
                    err += 2 * dx;
                }
                y += sy;
            }
        }
        return pts;
    }

    static std::vector<Point2i> bresenhamCircle(int xc, int yc, int r) {
        std::vector<Point2i> pts;
        if (r < 0) return pts;
        if (r == 0) {
            pts.push_back({xc, yc});
            return pts;
        }

        pts.reserve(static_cast<size_t>(8 * r + 4));
        int x = 0;
        int y = r;
        int d = 3 - 2 * r;

        auto plot8 = [&](int px, int py) {
            pts.push_back({xc + px, yc + py});
            pts.push_back({xc - px, yc + py});
            pts.push_back({xc + px, yc - py});
            pts.push_back({xc - px, yc - py});
            pts.push_back({xc + py, yc + px});
            pts.push_back({xc - py, yc + px});
            pts.push_back({xc + py, yc - px});
            pts.push_back({xc - py, yc - px});
        };

        while (y >= x) {
            plot8(x, y);
            ++x;
            if (d > 0) {
                --y;
                d += 4 * (x - y) + 10;
            } else {
                d += 4 * x + 6;
            }
        }
        return pts;
    }

    static std::vector<Point2i> rasterizeLine(RasterAlgorithm alg, int x0, int y0, int x1, int y1) {
        switch (alg) {
            case RasterAlgorithm::StepByStep:    return stepByStepLine(x0, y0, x1, y1);
            case RasterAlgorithm::Dda:           return ddaLine(x0, y0, x1, y1);
            case RasterAlgorithm::BresenhamLine: return bresenhamLine(x0, y0, x1, y1);
            default:                             return bresenhamLine(x0, y0, x1, y1);
        }
    }

    static QString traceBresenhamLine(int x0, int y0, int x1, int y1) {
        int dx = std::abs(x1 - x0);
        int dy = std::abs(y1 - y0);
        int sx = (x0 < x1) ? 1 : -1;
        int sy = (y0 < y1) ? 1 : -1;

        QString out;
        out += QString("Трассировка алгоритма Брезенхема для отрезка (%1, %2) -> (%3, %4)\n")
                   .arg(x0).arg(y0).arg(x1).arg(y1);
        out += QString("dx = %1, dy = %2, sx = %3, sy = %4\n\n").arg(dx).arg(dy).arg(sx).arg(sy);

        if (dx >= dy) {
            int err = 2 * dy - dx;
            out += QString("Начальная ошибка: err_0 = 2*dy - dx = %1\n").arg(err);
            out += "Шаг | err(до) | Пиксел  | Обновление err\n";
            out += "----+---------+---------+----------------------------------\n";
            int x = x0, y = y0, step = 1;
            while (true) {
                int errBefore = err;
                QString upd;
                if (x == x1 && y == y1) {
                    upd = "Конечная точка достигнута";
                } else if (err >= 0) {
                    y += sy;
                    err += 2 * (dy - dx);
                    upd = QString("err >= 0 -> y%1, err + 2*(dy-dx) = %2").arg(sy > 0 ? "+1" : "-1").arg(err);
                } else {
                    err += 2 * dy;
                    upd = QString("err < 0  -> y без изм., err + 2*dy = %1").arg(err);
                }
                out += QString("%1   | %2      | (%3, %4) | %5\n")
                           .arg(step++, 2).arg(errBefore, 4).arg(x).arg(y).arg(upd);
                if (x == x1 && y == y1) break;
                x += sx;
            }
        } else {
            int err = 2 * dx - dy;
            out += QString("Начальная ошибка (ведущая ось Y): err_0 = 2*dx - dy = %1\n").arg(err);
            out += "Шаг | err(до) | Пиксел  | Обновление err\n";
            out += "----+---------+---------+----------------------------------\n";
            int x = x0, y = y0, step = 1;
            while (true) {
                int errBefore = err;
                QString upd;
                if (x == x1 && y == y1) {
                    upd = "Конечная точка достигнута";
                } else if (err >= 0) {
                    x += sx;
                    err += 2 * (dx - dy);
                    upd = QString("err >= 0 -> x%1, err + 2*(dx-dy) = %2").arg(sx > 0 ? "+1" : "-1").arg(err);
                } else {
                    err += 2 * dx;
                    upd = QString("err < 0  -> x без изм., err + 2*dx = %1").arg(err);
                }
                out += QString("%1   | %2      | (%3, %4) | %5\n")
                           .arg(step++, 2).arg(errBefore, 4).arg(x).arg(y).arg(upd);
                if (x == x1 && y == y1) break;
                y += sy;
            }
        }
        return out;
    }

    static BenchmarkResult runBenchmark1000(int x0, int y0, int x1, int y1, int xc, int yc, int r) {
        constexpr int iterations = 1000;
        BenchmarkResult res;

        volatile size_t sink = 0;

        auto t0 = std::chrono::high_resolution_clock::now();
        for (int i = 0; i < iterations; ++i) {
            auto pts = stepByStepLine(x0, y0, x1, y1);
            sink += pts.size();
        }
        auto t1 = std::chrono::high_resolution_clock::now();
        res.stepMsPer1k = std::chrono::duration<double, std::milli>(t1 - t0).count();

        auto t2 = std::chrono::high_resolution_clock::now();
        for (int i = 0; i < iterations; ++i) {
            auto pts = ddaLine(x0, y0, x1, y1);
            sink += pts.size();
        }
        auto t3 = std::chrono::high_resolution_clock::now();
        res.ddaMsPer1k = std::chrono::duration<double, std::milli>(t3 - t2).count();

        auto t4 = std::chrono::high_resolution_clock::now();
        for (int i = 0; i < iterations; ++i) {
            auto pts = bresenhamLine(x0, y0, x1, y1);
            sink += pts.size();
        }
        auto t5 = std::chrono::high_resolution_clock::now();
        res.bresLineMsPer1k = std::chrono::duration<double, std::milli>(t5 - t4).count();

        auto t6 = std::chrono::high_resolution_clock::now();
        for (int i = 0; i < iterations; ++i) {
            auto pts = bresenhamCircle(xc, yc, r);
            sink += pts.size();
        }
        auto t7 = std::chrono::high_resolution_clock::now();
        res.bresCircleMsPer1k = std::chrono::duration<double, std::milli>(t7 - t6).count();

        (void)sink;
        return res;
    }
};

// ============================================================================
// 2. ХОЛСТ ДИСКРЕТНОЙ КООРДИНАТНОЙ СЕТКИ (RasterGridCanvas)
// ============================================================================

class RasterGridCanvas final : public QWidget {
    Q_OBJECT
public:
    explicit RasterGridCanvas(QWidget* parent = nullptr)
        : QWidget(parent) {
        setMinimumSize(560, 440);
    }

    void setSceneData(RasterAlgorithm lineAlg,
                      int x0, int y0, int x1, int y1,
                      const std::vector<Point2i>& linePts,
                      int xc, int yc, int r,
                      const std::vector<Point2i>& circlePts) {
        m_lineAlg = lineAlg;
        m_x0 = x0; m_y0 = y0; m_x1 = x1; m_y1 = y1;
        m_linePts = linePts;
        m_xc = xc; m_yc = yc; m_r = r;
        m_circlePts = circlePts;
        update();
    }

    int cellScale() const { return m_scale; }

    void setCellScale(int s) {
        m_scale = std::clamp(s, 10, 56);
        update();
        emit scaleChanged(m_scale);
    }

signals:
    void scaleChanged(int newScale);

protected:
    void wheelEvent(QWheelEvent* event) override {
        int delta = event->angleDelta().y();
        if (delta > 0) setCellScale(m_scale + 2);
        else if (delta < 0) setCellScale(m_scale - 2);
        event->accept();
    }

    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing, true);

        p.fillRect(rect(), QColor("#1E1F22"));

        int padLeft = 48;
        int padRight = 20;
        int padTop = 36;
        int padBottom = 42;

        QRect plotRect(padLeft, padTop,
                       std::max(40, width() - padLeft - padRight),
                       std::max(40, height() - padTop - padBottom));

        p.fillRect(plotRect, QColor("#25272B"));

        // Начало координат (0, 0) привязано к левому нижнему краю рабочей области
        double originX = static_cast<double>(plotRect.left());
        double originY = static_cast<double>(plotRect.bottom());
        double s = static_cast<double>(m_scale);

        int maxGridX = std::max(1, static_cast<int>(std::floor(plotRect.width() / s)));
        int maxGridY = std::max(1, static_cast<int>(std::floor(plotRect.height() / s)));

        // Линии сетки и подписи осей
        QFont f = font();
        f.setPointSize(8);
        p.setFont(f);

        int labelStepX = (m_scale < 18) ? 2 : 1;
        int labelStepY = (m_scale < 18) ? 2 : 1;

        for (int gx = 0; gx <= maxGridX; ++gx) {
            double sx = originX + static_cast<double>(gx) * s;
            if (sx > plotRect.right() + 0.5) break;

            p.setPen(QPen(QColor(gx == 0 ? "#7A808A" : "#34373D"), gx == 0 ? 1.5 : 1.0));
            p.drawLine(QPointF(sx, plotRect.top()), QPointF(sx, plotRect.bottom()));

            if (gx % labelStepX == 0) {
                p.setPen(QColor("#B4B8BF"));
                p.drawText(QRectF(sx - 14, plotRect.bottom() + 4, 28, 16),
                           Qt::AlignCenter, QString::number(gx));
            }
        }

        for (int gy = 0; gy <= maxGridY; ++gy) {
            double sy = originY - static_cast<double>(gy) * s;
            if (sy < plotRect.top() - 0.5) break;

            p.setPen(QPen(QColor(gy == 0 ? "#7A808A" : "#34373D"), gy == 0 ? 1.5 : 1.0));
            p.drawLine(QPointF(plotRect.left(), sy), QPointF(plotRect.right(), sy));

            if (gy % labelStepY == 0) {
                p.setPen(QColor("#B4B8BF"));
                p.drawText(QRectF(4, sy - 9, padLeft - 10, 18),
                           Qt::AlignRight | Qt::AlignVCenter, QString::number(gy));
            }
        }

        // Отрисовка ячеек растра для отрезка (синий)
        for (const Point2i& pt : m_linePts) {
            double cellLeft = originX + (static_cast<double>(pt.x) - 0.5) * s;
            double cellTop  = originY - (static_cast<double>(pt.y) + 0.5) * s;
            QRectF cell(cellLeft, cellTop, s, s);

            p.fillRect(cell, QColor(53, 116, 240, 115));
            p.setPen(QPen(QColor("#6EA8FE"), 1.3));
            p.drawRect(cell);

            if (m_scale >= 16) {
                p.setPen(QColor("#FFFFFF"));
                p.setBrush(QColor("#56A8F5"));
                p.drawEllipse(QPointF(cell.center()), 2.5, 2.5);
            }
        }

        // Отрисовка ячеек растра для окружности Брезенхема (изумрудный)
        for (const Point2i& pt : m_circlePts) {
            double cellLeft = originX + (static_cast<double>(pt.x) - 0.5) * s;
            double cellTop  = originY - (static_cast<double>(pt.y) + 0.5) * s;
            QRectF cell(cellLeft, cellTop, s, s);

            p.fillRect(cell, QColor(46, 204, 113, 110));
            p.setPen(QPen(QColor("#58D68D"), 1.3));
            p.drawRect(cell);

            if (m_scale >= 16) {
                p.setPen(QColor("#FFFFFF"));
                p.setBrush(QColor("#2ECC71"));
                p.drawEllipse(QPointF(cell.center()), 2.5, 2.5);
            }
        }

        // Идеальный непрерывный отрезок
        QPointF p0Screen(originX + static_cast<double>(m_x0) * s,
                         originY - static_cast<double>(m_y0) * s);
        QPointF p1Screen(originX + static_cast<double>(m_x1) * s,
                         originY - static_cast<double>(m_y1) * s);
        p.setPen(QPen(QColor("#FF6B6B"), 2.0, Qt::SolidLine));
        p.drawLine(p0Screen, p1Screen);

        // Идеальная непрерывная окружность
        QPointF cScreen(originX + static_cast<double>(m_xc) * s,
                        originY - static_cast<double>(m_yc) * s);
        double rPix = static_cast<double>(m_r) * s;
        p.setPen(QPen(QColor("#F39C12"), 1.8, Qt::DashLine));
        p.setBrush(Qt::NoBrush);
        p.drawEllipse(cScreen, rPix, rPix);

        // Маркер центра окружности
        p.setPen(QPen(QColor("#58D68D"), 2.0));
        p.drawLine(QPointF(cScreen.x() - 5, cScreen.y()), QPointF(cScreen.x() + 5, cScreen.y()));
        p.drawLine(QPointF(cScreen.x(), cScreen.y() - 5), QPointF(cScreen.x(), cScreen.y() + 5));

        // Подписи ключевых точек
        p.setPen(QColor("#FFFFFF"));
        p.drawText(p0Screen + QPointF(4, -6), QString("P1(%1,%2)").arg(m_x0).arg(m_y0));
        p.drawText(p1Screen + QPointF(4, -6), QString("P2(%1,%2)").arg(m_x1).arg(m_y1));
        p.setPen(QColor("#58D68D"));
        p.drawText(cScreen + QPointF(6, -6), QString("C(%1,%2), R=%3").arg(m_xc).arg(m_yc).arg(m_r));

        // Рамка области и подписи осей
        p.setPen(QPen(QColor("#5A5E63"), 1.2));
        p.setBrush(Qt::NoBrush);
        p.drawRect(plotRect);

        p.setPen(QColor("#DFE1E5"));
        QFont titleFont = font();
        titleFont.setPointSize(10);
        titleFont.setBold(true);
        p.setFont(titleFont);
        p.drawText(QRect(padLeft, 6, plotRect.width(), 22), Qt::AlignCenter,
                   QString("Дискретная сетка координат (Масштаб: %1 px/ед., привязка к целым узлам)").arg(m_scale));

        QFont axisFont = font();
        axisFont.setPointSize(9);
        axisFont.setBold(true);
        p.setFont(axisFont);
        p.drawText(QRect(padLeft, height() - 18, plotRect.width(), 16), Qt::AlignCenter,
                   "Ось X (целочисленные координаты сетки)");

        p.save();
        p.translate(14, plotRect.center().y());
        p.rotate(-90);
        p.drawText(QRect(-120, -10, 240, 20), Qt::AlignCenter, "Ось Y (целочисленные координаты сетки)");
        p.restore();
    }

private:
    int m_scale = 24;
    RasterAlgorithm m_lineAlg = RasterAlgorithm::BresenhamLine;
    int m_x0 = 2, m_y0 = 2, m_x1 = 12, m_y1 = 8;
    std::vector<Point2i> m_linePts;
    int m_xc = 9, m_yc = 10, m_r = 4;
    std::vector<Point2i> m_circlePts;
};

// ============================================================================
// 3. ГРАФИК СРАВНЕНИЯ ВРЕМЕНИ ВЫПОЛНЕНИЯ (BenchmarkChartWidget)
// ============================================================================

class BenchmarkChartWidget final : public QWidget {
    Q_OBJECT
public:
    explicit BenchmarkChartWidget(QWidget* parent = nullptr)
        : QWidget(parent) {
        setMinimumHeight(200);
    }

    void setBenchmark(const BenchmarkResult& b) {
        m_bench = b;
        update();
    }

protected:
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing, true);

        p.fillRect(rect(), QColor("#1E1F22"));
        p.setPen(QPen(QColor("#3C3F41"), 1));
        p.drawRoundedRect(rect().adjusted(0, 0, -1, -1), 4, 4);

        struct BarItem {
            QString name;
            double ms;
            QColor color;
        };

        std::vector<BarItem> bars = {
            { "Пошаговый", m_bench.stepMsPer1k,       QColor("#E74C3C") },
            { "ЦДА (DDA)", m_bench.ddaMsPer1k,        QColor("#F39C12") },
            { "Брез. отр.", m_bench.bresLineMsPer1k,  QColor("#3574F0") },
            { "Брез. круг", m_bench.bresCircleMsPer1k, QColor("#2ECC71") }
        };

        double maxVal = 0.01;
        for (const auto& b : bars) {
            if (b.ms > maxVal) maxVal = b.ms;
        }

        int padLeft = 16, padRight = 16, padTop = 28, padBottom = 34;
        int plotW = std::max(40, width() - padLeft - padRight);
        int plotH = std::max(40, height() - padTop - padBottom);

        p.setPen(QColor("#6EA8FE"));
        QFont tf = font();
        tf.setBold(true);
        p.setFont(tf);
        p.drawText(QRect(padLeft, 6, plotW, 18), Qt::AlignCenter,
                   "Время на 1000 примитивов (мс, меньше — лучше)");

        int n = static_cast<int>(bars.size());
        int slotW = plotW / n;
        int barW = std::max(24, slotW - 26);

        QFont lf = font();
        lf.setPointSize(8);
        p.setFont(lf);

        for (int i = 0; i < n; ++i) {
            double ratio = std::clamp(bars[static_cast<size_t>(i)].ms / maxVal, 0.0, 1.0);
            int bh = static_cast<int>(std::round(ratio * static_cast<double>(plotH - 18)));
            int bx = padLeft + i * slotW + (slotW - barW) / 2;
            int by = padTop + plotH - bh;

            p.fillRect(bx, by, barW, bh, bars[static_cast<size_t>(i)].color);
            p.setPen(QColor("#DFE1E5"));
            p.drawText(QRect(bx - 8, by - 16, barW + 16, 15), Qt::AlignCenter,
                       QString::number(bars[static_cast<size_t>(i)].ms, 'f', 2));
            p.drawText(QRect(padLeft + i * slotW, padTop + plotH + 6, slotW, 18), Qt::AlignCenter,
                       bars[static_cast<size_t>(i)].name);
        }
    }

private:
    BenchmarkResult m_bench;
};

// ============================================================================
// 4. ГЛАВНОЕ ОКНО ПРИЛОЖЕНИЯ (MainWindow)
// ============================================================================

class MainWindow final : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(QWidget* parent = nullptr)
        : QMainWindow(parent) {
        setWindowTitle("RasterAlgorithmsStudio v1.2 [C++17 / Qt 6.5] — Лабораторная работа № 4");
        resize(1260, 760);

        applyDarkTheme();
        setupUi();
        rebuildAndMeasure();
    }

private slots:
    void onZoomIn() {
        m_canvas->setCellScale(m_canvas->cellScale() + 4);
    }

    void onZoomOut() {
        m_canvas->setCellScale(m_canvas->cellScale() - 4);
    }

    void onScaleLabelUpdated(int s) {
        m_scaleValueLabel->setText(QString("Масштаб сетки: [ %1 px/ед. ]").arg(s));
    }

    void rebuildAndMeasure() {
        RasterAlgorithm alg = RasterAlgorithm::BresenhamLine;
        int id = m_algGroup->checkedId();
        if (id == 0) alg = RasterAlgorithm::StepByStep;
        else if (id == 1) alg = RasterAlgorithm::Dda;
        else if (id == 2) alg = RasterAlgorithm::BresenhamLine;
        else if (id == 3) alg = RasterAlgorithm::BresenhamCircle;

        int x0 = m_x0Spin->value();
        int y0 = m_y0Spin->value();
        int x1 = m_x1Spin->value();
        int y1 = m_y1Spin->value();
        int xc = m_xcSpin->value();
        int yc = m_ycSpin->value();
        int r  = m_rSpin->value();

        std::vector<Point2i> linePts = RasterEngine::rasterizeLine(alg, x0, y0, x1, y1);
        std::vector<Point2i> circlePts = RasterEngine::bresenhamCircle(xc, yc, r);

        m_canvas->setSceneData(alg, x0, y0, x1, y1, linePts, xc, yc, r, circlePts);

        BenchmarkResult bench = RasterEngine::runBenchmark1000(x0, y0, x1, y1, xc, yc, r);
        m_benchChart->setBenchmark(bench);

        int dx = std::abs(x1 - x0);
        int dy = std::abs(y1 - y0);

        m_statsLabel->setText(
            QString("Пикселей в отрезке: %1 (dx=%2, dy=%3)\n"
                    "Пикселей в окружн.: %4 (8 октантов)\n"
                    "Брезенхем (отрезок): %5 мс / 1k\n"
                    "Брезенхем (круг):    %6 мс / 1k\n"
                    "ЦДА (DDA):           %7 мс / 1k\n"
                    "Пошаговый:           %8 мс / 1k")
                .arg(linePts.size()).arg(dx).arg(dy)
                .arg(circlePts.size())
                .arg(bench.bresLineMsPer1k, 0, 'f', 2)
                .arg(bench.bresCircleMsPer1k, 0, 'f', 2)
                .arg(bench.ddaMsPer1k, 0, 'f', 2)
                .arg(bench.stepMsPer1k, 0, 'f', 2)
        );

        m_traceEdit->setPlainText(RasterEngine::traceBresenhamLine(x0, y0, x1, y1));

        QString algName = "Алгоритм Брезенхема (Отрезок)";
        if (id == 0) algName = "Пошаговый алгоритм (Step-by-Step)";
        else if (id == 1) algName = "Алгоритм ЦДА (DDA)";
        else if (id == 3) algName = "Алгоритм Брезенхема (Окружность)";

        m_statusLabel->setText(
            QString("Статус C++ Engine: %1. Отрезок (%2,%3)->(%4,%5) [%6 px], окружность C(%7,%8) R=%9 [%10 px].")
                .arg(algName).arg(x0).arg(y0).arg(x1).arg(y1).arg(linePts.size())
                .arg(xc).arg(yc).arg(r).arg(circlePts.size())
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
            QSpinBox {
                background-color: #1E1F22;
                color: #FFFFFF;
                border: 1px solid #4E5157;
                border-radius: 4px;
                padding: 3px 6px;
                max-width: 68px;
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

        // Левая панель управления и измерений
        auto* leftCard = new QFrame();
        leftCard->setObjectName("Card");
        leftCard->setFixedWidth(320);
        auto* leftLayout = new QVBoxLayout(leftCard);
        leftLayout->setContentsMargins(12, 12, 12, 12);
        leftLayout->setSpacing(8);

        auto* algTitle = new QLabel("1. Алгоритм растеризации");
        algTitle->setStyleSheet("color: #56A8F5; font-weight: bold;");

        m_algGroup = new QButtonGroup(this);
        auto* rbStep     = new QRadioButton("Пошаговый алгоритм (Step-by-Step)");
        auto* rbDda      = new QRadioButton("Алгоритм ЦДА (DDA)");
        auto* rbBresLine = new QRadioButton("Алгоритм Брезенхема (Отрезок)");
        auto* rbBresCirc = new QRadioButton("Алгоритм Брезенхема (Окружность)");
        rbBresLine->setChecked(true);

        m_algGroup->addButton(rbStep, 0);
        m_algGroup->addButton(rbDda, 1);
        m_algGroup->addButton(rbBresLine, 2);
        m_algGroup->addButton(rbBresCirc, 3);
        connect(m_algGroup, &QButtonGroup::idClicked, this, [this](int) { rebuildAndMeasure(); });

        auto* coordTitle = new QLabel("2. Координаты и масштаб сетки");
        coordTitle->setStyleSheet("color: #56A8F5; font-weight: bold;");

        auto* coordGrid = new QGridLayout();
        coordGrid->setSpacing(4);

        auto makeSpin = [&](int val, int minV, int maxV) {
            auto* sp = new QSpinBox();
            sp->setRange(minV, maxV);
            sp->setValue(val);
            connect(sp, QOverload<int>::of(&QSpinBox::valueChanged), this, [this](int) { rebuildAndMeasure(); });
            return sp;
        };

        m_x0Spin = makeSpin(2, 0, 120);
        m_y0Spin = makeSpin(2, 0, 120);
        m_x1Spin = makeSpin(12, 0, 120);
        m_y1Spin = makeSpin(8, 0, 120);
        m_xcSpin = makeSpin(9, 0, 120);
        m_ycSpin = makeSpin(10, 0, 120);
        m_rSpin  = makeSpin(4, 0, 60);

        coordGrid->addWidget(new QLabel("P1 (x0, y0):"), 0, 0);
        coordGrid->addWidget(m_x0Spin, 0, 1);
        coordGrid->addWidget(m_y0Spin, 0, 2);

        coordGrid->addWidget(new QLabel("P2 (x1, y1):"), 1, 0);
        coordGrid->addWidget(m_x1Spin, 1, 1);
        coordGrid->addWidget(m_y1Spin, 1, 2);

        coordGrid->addWidget(new QLabel("Центр (xc, yc):"), 2, 0);
        coordGrid->addWidget(m_xcSpin, 2, 1);
        coordGrid->addWidget(m_ycSpin, 2, 2);

        coordGrid->addWidget(new QLabel("Радиус R:"), 3, 0);
        coordGrid->addWidget(m_rSpin, 3, 1);

        auto* scaleRow = new QHBoxLayout();
        m_scaleValueLabel = new QLabel("Масштаб сетки: [ 24 px/ед. ]");
        m_scaleValueLabel->setStyleSheet("color: #F39C12; font-weight: 600;");
        auto* btnPlus = new QPushButton("+");
        auto* btnMinus = new QPushButton("-");
        btnPlus->setFixedWidth(34);
        btnMinus->setFixedWidth(34);
        connect(btnPlus, &QPushButton::clicked, this, &MainWindow::onZoomIn);
        connect(btnMinus, &QPushButton::clicked, this, &MainWindow::onZoomOut);
        scaleRow->addWidget(m_scaleValueLabel);
        scaleRow->addStretch(1);
        scaleRow->addWidget(btnPlus);
        scaleRow->addWidget(btnMinus);

        auto* btnRebuild = new QPushButton("Построить и измерить время");
        btnRebuild->setObjectName("BtnPrimary");
        connect(btnRebuild, &QPushButton::clicked, this, &MainWindow::rebuildAndMeasure);

        auto* statsCard = new QFrame();
        statsCard->setStyleSheet("background-color: #1E1F22; border: 1px solid #3C3F41; border-radius: 4px;");
        auto* stLayout = new QVBoxLayout(statsCard);
        stLayout->setContentsMargins(8, 8, 8, 8);
        auto* stTitle = new QLabel("Замеры времени и параметры:");
        stTitle->setStyleSheet("color: #F39C12; font-weight: bold; border: none;");
        m_statsLabel = new QLabel("");
        m_statsLabel->setStyleSheet("font-family: Consolas, monospace; font-size: 11px; border: none;");
        stLayout->addWidget(stTitle);
        stLayout->addWidget(m_statsLabel);

        leftLayout->addWidget(algTitle);
        leftLayout->addWidget(rbStep);
        leftLayout->addWidget(rbDda);
        leftLayout->addWidget(rbBresLine);
        leftLayout->addWidget(rbBresCirc);
        leftLayout->addWidget(coordTitle);
        leftLayout->addLayout(coordGrid);
        leftLayout->addLayout(scaleRow);
        leftLayout->addWidget(btnRebuild);
        leftLayout->addWidget(statsCard, 1);

        // Правая область: Вкладки (Сетка растеризации / Трассировка и сравнение)
        m_tabs = new QTabWidget();

        m_canvas = new RasterGridCanvas();
        connect(m_canvas, &RasterGridCanvas::scaleChanged, this, &MainWindow::onScaleLabelUpdated);
        m_tabs->addTab(m_canvas, "Дискретная сетка и примитивы");

        auto* traceTab = new QWidget();
        auto* traceLayout = new QVBoxLayout(traceTab);
        traceLayout->setContentsMargins(10, 10, 10, 10);
        traceLayout->setSpacing(10);

        m_traceEdit = new QTextEdit();
        m_traceEdit->setReadOnly(true);
        m_benchChart = new BenchmarkChartWidget();

        traceLayout->addWidget(m_traceEdit, 1);
        traceLayout->addWidget(m_benchChart);
        m_tabs->addTab(traceTab, "Пошаговая трассировка и замеры времени");

        mainRow->addWidget(leftCard);
        mainRow->addWidget(m_tabs, 1);

        // Нижняя строка статуса
        auto* statusCard = new QFrame();
        statusCard->setStyleSheet("background-color: #232D26; border: 1px solid #3D6E49; border-radius: 6px;");
        auto* statusLayout = new QVBoxLayout(statusCard);
        statusLayout->setContentsMargins(12, 8, 12, 8);
        m_statusLabel = new QLabel("Статус C++ Engine: Готов к работе.");
        m_statusLabel->setStyleSheet("color: #DFE1E5; border: none;");
        statusLayout->addWidget(m_statusLabel);

        root->addLayout(mainRow, 1);
        root->addWidget(statusCard);
    }

    QButtonGroup* m_algGroup = nullptr;
    QSpinBox* m_x0Spin = nullptr;
    QSpinBox* m_y0Spin = nullptr;
    QSpinBox* m_x1Spin = nullptr;
    QSpinBox* m_y1Spin = nullptr;
    QSpinBox* m_xcSpin = nullptr;
    QSpinBox* m_ycSpin = nullptr;
    QSpinBox* m_rSpin  = nullptr;

    QLabel* m_scaleValueLabel = nullptr;
    QLabel* m_statsLabel = nullptr;
    QLabel* m_statusLabel = nullptr;

    QTabWidget* m_tabs = nullptr;
    RasterGridCanvas* m_canvas = nullptr;
    QTextEdit* m_traceEdit = nullptr;
    BenchmarkChartWidget* m_benchChart = nullptr;
};

// ============================================================================
// 5. ТОЧКА ВХОДА
// ============================================================================

int main(int argc, char* argv[]) {
    QApplication app(argc, argv);
    MainWindow w;
    w.show();
    return app.exec();
}

#include "main.moc"