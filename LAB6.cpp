#include <QApplication>
#include <QMainWindow>
#include <QWidget>
#include <QPushButton>
#include <QSpinBox>
#include <QDoubleSpinBox>
#include <QCheckBox>
#include <QLabel>
#include <QFrame>
#include <QTextEdit>
#include <QTabWidget>
#include <QPainter>
#include <QMouseEvent>
#include <QColor>
#include <QString>
#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QGridLayout>
#include <QStyleFactory>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <utility>
#include <vector>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// ============================================================================
// 1. МАТЕМАТИКА 3D, ВЕКТОРЫ И МАТРИЦЫ 4x4
// ============================================================================

struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    Vec3 operator+(const Vec3& o) const { return { x + o.x, y + o.y, z + o.z }; }
    Vec3 operator-(const Vec3& o) const { return { x - o.x, y - o.y, z - o.z }; }
    Vec3 operator*(double s) const { return { x * s, y * s, z * s }; }

    double dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }

    Vec3 cross(const Vec3& o) const {
        return {
            y * o.z - z * o.y,
            z * o.x - x * o.z,
            x * o.y - y * o.x
        };
    }

    double length() const { return std::sqrt(x * x + y * y + z * z); }

    Vec3 normalized() const {
        double len = length();
        if (len <= 1e-12) return { 0.0, 0.0, 1.0 };
        return { x / len, y / len, z / len };
    }
};

struct Vec4 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double w = 1.0;
};

struct Mat4 {
    std::array<std::array<double, 4>, 4> m{};

    double& operator()(int r, int c) { return m[static_cast<size_t>(r)][static_cast<size_t>(c)]; }
    double operator()(int r, int c) const { return m[static_cast<size_t>(r)][static_cast<size_t>(c)]; }

    static Mat4 identity() {
        Mat4 res{};
        for (int i = 0; i < 4; ++i) res(i, i) = 1.0;
        return res;
    }

    static Mat4 translation(double tx, double ty, double tz) {
        Mat4 res = identity();
        res(0, 3) = tx;
        res(1, 3) = ty;
        res(2, 3) = tz;
        return res;
    }

    static Mat4 scale(double sx, double sy, double sz) {
        Mat4 res{};
        res(0, 0) = sx;
        res(1, 1) = sy;
        res(2, 2) = sz;
        res(3, 3) = 1.0;
        return res;
    }

    static Mat4 rotationX(double rad) {
        Mat4 res = identity();
        double c = std::cos(rad), s = std::sin(rad);
        res(1, 1) = c;  res(1, 2) = -s;
        res(2, 1) = s;  res(2, 2) = c;
        return res;
    }

    static Mat4 rotationY(double rad) {
        Mat4 res = identity();
        double c = std::cos(rad), s = std::sin(rad);
        res(0, 0) = c;  res(0, 2) = s;
        res(2, 0) = -s; res(2, 2) = c;
        return res;
    }

    static Mat4 rotationZ(double rad) {
        Mat4 res = identity();
        double c = std::cos(rad), s = std::sin(rad);
        res(0, 0) = c;  res(0, 1) = -s;
        res(1, 0) = s;  res(1, 1) = c;
        return res;
    }

    static Mat4 rotationAxis(const Vec3& p1, const Vec3& p2, double angleRad) {
        Vec3 u = (p2 - p1).normalized();
        double c = std::cos(angleRad);
        double s = std::sin(angleRad);
        double omc = 1.0 - c;

        Mat4 R = identity();
        R(0, 0) = c + u.x * u.x * omc;
        R(0, 1) = u.x * u.y * omc - u.z * s;
        R(0, 2) = u.x * u.z * omc + u.y * s;

        R(1, 0) = u.y * u.x * omc + u.z * s;
        R(1, 1) = c + u.y * u.y * omc;
        R(1, 2) = u.y * u.z * omc - u.x * s;

        R(2, 0) = u.z * u.x * omc - u.y * s;
        R(2, 1) = u.z * u.y * omc + u.x * s;
        R(2, 2) = c + u.z * u.z * omc;

        return translation(p1.x, p1.y, p1.z) * R * translation(-p1.x, -p1.y, -p1.z);
    }

    static Mat4 lookAt(const Vec3& eye, const Vec3& target, const Vec3& up) {
        Vec3 f = (target - eye).normalized();
        Vec3 r = f.cross(up).normalized();
        Vec3 u = r.cross(f);

        Mat4 v = identity();
        v(0, 0) = r.x;  v(0, 1) = r.y;  v(0, 2) = r.z;  v(0, 3) = -r.dot(eye);
        v(1, 0) = u.x;  v(1, 1) = u.y;  v(1, 2) = u.z;  v(1, 3) = -u.dot(eye);
        v(2, 0) = -f.x; v(2, 1) = -f.y; v(2, 2) = -f.z; v(2, 3) = f.dot(eye);
        return v;
    }

    static Mat4 perspective(double fovDeg, double aspect, double zNear, double zFar) {
        Mat4 p{};
        double rad = fovDeg * M_PI / 180.0;
        double f = 1.0 / std::tan(rad * 0.5);
        p(0, 0) = f / std::max(0.1, aspect);
        p(1, 1) = f;
        p(2, 2) = (zFar + zNear) / (zNear - zFar);
        p(2, 3) = (2.0 * zFar * zNear) / (zNear - zFar);
        p(3, 2) = -1.0;
        return p;
    }

    Mat4 operator*(const Mat4& o) const {
        Mat4 res{};
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c) {
                double sum = 0.0;
                for (int k = 0; k < 4; ++k) {
                    sum += (*this)(r, k) * o(k, c);
                }
                res(r, c) = sum;
            }
        }
        return res;
    }

    Vec4 multiply(const Vec4& v) const {
        return {
            m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z + m[0][3] * v.w,
            m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z + m[1][3] * v.w,
            m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z + m[2][3] * v.w,
            m[3][0] * v.x + m[3][1] * v.y + m[3][2] * v.z + m[3][3] * v.w
        };
    }

    Vec3 transformPoint(const Vec3& p) const {
        Vec4 h = multiply({ p.x, p.y, p.z, 1.0 });
        if (std::abs(h.w) > 1e-12) {
            return { h.x / h.w, h.y / h.w, h.z / h.w };
        }
        return { h.x, h.y, h.z };
    }

    double determinant3x3() const {
        return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
             - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
             + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    }

    double frobeniusNorm() const {
        double s = 0.0;
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c) {
                s += m[r][c] * m[r][c];
            }
        }
        return std::sqrt(s);
    }

    Mat4 operator-(const Mat4& o) const {
        Mat4 res{};
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c) {
                res(r, c) = (*this)(r, c) - o(r, c);
            }
        }
        return res;
    }

    QString formatText() const {
        QString s;
        for (int r = 0; r < 4; ++r) {
            s += QString("[ %1  %2  %3  %4 ]\n")
                     .arg((*this)(r, 0), 6, 'f', 2)
                     .arg((*this)(r, 1), 6, 'f', 2)
                     .arg((*this)(r, 2), 6, 'f', 2)
                     .arg((*this)(r, 3), 6, 'f', 2);
        }
        return s;
    }
};

// ============================================================================
// 2. ГЕНЕРАТОР ДЕТАЛИ ПО SEED, ТОПОЛОГИЯ И ОСВЕЩЕНИЕ ЛАМБЕРТА
// ============================================================================

struct TriangleIdx {
    int i0 = 0;
    int i1 = 0;
    int i2 = 0;
};

struct GeneratedPart {
    int seed = 104;
    int teethN = 7;       // N in {5,6,7,8}
    int holeSidesM = 6;   // M in {3,4,5,6}
    double rOut = 92.0;
    double rIn = 62.0;
    double rHole = 22.0;
    double dx = 0.0;
    double dy = 0.0;
    double depthH = 65.0;
    double twistDeg = 35.6;
    double taperK = 0.85;

    std::vector<Vec3> vertices;
    std::vector<TriangleIdx> triangles;

    int V = 0;
    int E = 0;
    int F = 0;
    int eulerChi = 0;
    Vec3 centroid{ 0.0, 0.0, 0.0 };
    double surfaceArea = 0.0;
};

class MeshGenerator {
public:
    static GeneratedPart generateFromSeed(int seed) {
        uint32_t s = static_cast<uint32_t>(std::abs(seed)) * 2654435761u + 1013904223u;
        auto nextU32 = [&s]() -> uint32_t {
            s ^= s << 13;
            s ^= s >> 17;
            s ^= s << 5;
            return s;
        };
        auto next01 = [&nextU32]() -> double {
            return static_cast<double>(nextU32() & 0xFFFFFFu) / static_cast<double>(0x1000000u);
        };

        GeneratedPart part;
        part.seed = seed;

        const int nChoices[4] = { 5, 6, 7, 8 };
        const int mChoices[4] = { 3, 4, 5, 6 };
        part.teethN = nChoices[nextU32() % 4];
        part.holeSidesM = mChoices[nextU32() % 4];

        part.rOut = 80.0 + next01() * 24.0;
        part.rIn  = part.rOut * (0.62 + next01() * 0.12);
        part.rHole = 16.0 + next01() * 14.0;
        part.dx = (next01() - 0.5) * 16.0;
        part.dy = (next01() - 0.5) * 16.0;
        part.depthH = 48.0 + next01() * 32.0;
        part.twistDeg = 22.0 + next01() * 26.0;
        part.taperK = 0.78 + next01() * 0.18;

        int K = part.teethN * 2; // вершин в звездчатом внешнем контуре
        int M = part.holeSidesM; // вершин в многоугольном отверстии
        int ringCount = K + M;

        // Передняя грань (Z = 0): [0 .. ringCount - 1]
        // Задняя грань (Z = H): [ringCount .. 2 * ringCount - 1]
        part.vertices.resize(static_cast<size_t>(2 * ringCount));

        double twistRad = part.twistDeg * M_PI / 180.0;
        double cosT = std::cos(twistRad);
        double sinT = std::sin(twistRad);

        for (int i = 0; i < K; ++i) {
            double theta = (2.0 * M_PI * i) / static_cast<double>(K);
            double r = (i % 2 == 0) ? part.rOut : part.rIn;
            double x0 = r * std::cos(theta) + part.dx;
            double y0 = r * std::sin(theta) + part.dy;

            part.vertices[static_cast<size_t>(i)] = { x0, y0, 0.0 };

            double xs = x0 * part.taperK;
            double ys = y0 * part.taperK;
            double xb = xs * cosT - ys * sinT;
            double yb = xs * sinT + ys * cosT;
            part.vertices[static_cast<size_t>(ringCount + i)] = { xb, yb, part.depthH };
        }

        for (int j = 0; j < M; ++j) {
            double phi = (2.0 * M_PI * j) / static_cast<double>(M);
            double x0 = part.rHole * std::cos(phi) + part.dx;
            double y0 = part.rHole * std::sin(phi) + part.dy;

            int idxFront = K + j;
            part.vertices[static_cast<size_t>(idxFront)] = { x0, y0, 0.0 };

            double xs = x0 * part.taperK;
            double ys = y0 * part.taperK;
            double xb = xs * cosT - ys * sinT;
            double yb = xs * sinT + ys * cosT;
            part.vertices[static_cast<size_t>(ringCount + idxFront)] = { xb, yb, part.depthH };
        }

        // Триангуляция передней и задней граней (по 2 треугольника на каждый сектор кольца)
        auto addQuadTriangles = [&](int a, int b, int c, int d, bool flipWinding) {
            if (!flipWinding) {
                part.triangles.push_back({ a, b, c });
                part.triangles.push_back({ a, c, d });
            } else {
                part.triangles.push_back({ a, c, b });
                part.triangles.push_back({ a, d, c });
            }
        };

        // Внешний кольцевой пояс (передняя Z=0 и задняя Z=H)
        for (int i = 0; i < K; ++i) {
            int nextI = (i + 1) % K;
            int fOut = i;
            int fOutNext = nextI;
            int fHoleNext = K + (nextI % M);
            int fHole = K + (i % M);
            addQuadTriangles(fOut, fOutNext, fHoleNext, fHole, true);

            int bOut = ringCount + i;
            int bOutNext = ringCount + nextI;
            int bHoleNext = ringCount + K + (nextI % M);
            int bHole = ringCount + K + (i % M);
            addQuadTriangles(bOut, bOutNext, bHoleNext, bHole, false);
        }

        // Боковая стенка внешнего контура (между передним и задним кольцом)
        for (int i = 0; i < K; ++i) {
            int nextI = (i + 1) % K;
            int f0 = i;
            int f1 = nextI;
            int b1 = ringCount + nextI;
            int b0 = ringCount + i;
            addQuadTriangles(f0, f1, b1, b0, false);
        }

        // Боковая стенка сквозного отверстия (между передним и задним отверстием)
        for (int j = 0; j < M; ++j) {
            int nextJ = (j + 1) % M;
            int f0 = K + j;
            int f1 = K + nextJ;
            int b1 = ringCount + K + nextJ;
            int b0 = ringCount + K + j;
            addQuadTriangles(f0, f1, b1, b0, true);
        }

        computeTopologyAndMetrics(part);
        return part;
    }

    static void computeTopologyAndMetrics(GeneratedPart& part) {
        part.V = static_cast<int>(part.vertices.size());
        part.F = static_cast<int>(part.triangles.size());

        std::map<std::pair<int, int>, int> uniqueEdges;
        double areaSum = 0.0;
        Vec3 centroidSum{ 0.0, 0.0, 0.0 };

        for (const auto& t : part.triangles) {
            int idx[3] = { t.i0, t.i1, t.i2 };
            for (int e = 0; e < 3; ++e) {
                int a = idx[e];
                int b = idx[(e + 1) % 3];
                if (a > b) std::swap(a, b);
                uniqueEdges[{ a, b }] = 1;
            }

            const Vec3& p0 = part.vertices[static_cast<size_t>(t.i0)];
            const Vec3& p1 = part.vertices[static_cast<size_t>(t.i1)];
            const Vec3& p2 = part.vertices[static_cast<size_t>(t.i2)];
            Vec3 cr = (p1 - p0).cross(p2 - p0);
            areaSum += 0.5 * cr.length();

            Vec3 triCenter = (p0 + p1 + p2) * (1.0 / 3.0);
            centroidSum = centroidSum + triCenter;
        }

        part.E = static_cast<int>(uniqueEdges.size());
        part.eulerChi = part.V - part.E + part.F;
        part.surfaceArea = areaSum;
        if (part.F > 0) {
            part.centroid = centroidSum * (1.0 / static_cast<double>(part.F));
        }
    }

    static double lambertIntensity(const Vec3& normal, const Vec3& lightDir, double ambient = 0.24) {
        Vec3 n = normal.normalized();
        Vec3 l = lightDir.normalized();
        double diff = std::max(0.0, n.dot(l));
        return std::min(1.0, ambient + (1.0 - ambient) * diff);
    }
};

// ============================================================================
// 3. ПРОГРАММНЫЙ Z-БУФЕР + ПЕРСПЕКТИВА И 3 ОРТОГРАФИЧЕСКИЕ ПРОЕКЦИИ
// ============================================================================

struct RenderConfig {
    Mat4 modelMatrix = Mat4::identity();
    Vec3 axisP1{ -60.0, -40.0, 0.0 };
    Vec3 axisP2{  60.0,  40.0, 65.0 };
    bool showAxis = true;
    bool backFaceCulling = true;
    bool useZBuffer = true;
    Vec3 lightDir{ 0.50, 0.50, 0.85 };
    double yawDeg = 35.0;
    double pitchDeg = 24.0;
    double camDistance = 340.0;
};

class PerspectiveZBufferWidget final : public QWidget {
    Q_OBJECT
public:
    explicit PerspectiveZBufferWidget(QWidget* parent = nullptr)
        : QWidget(parent) {
        setMinimumSize(420, 320);
        setCursor(Qt::OpenHandCursor);
    }

    void setScene(const GeneratedPart& part, const RenderConfig& cfg) {
        m_part = part;
        m_cfg = cfg;
        update();
    }

    void setCameraAngles(double yaw, double pitch) {
        m_cfg.yawDeg = yaw;
        m_cfg.pitchDeg = std::clamp(pitch, -80.0, 80.0);
        update();
    }

signals:
    void cameraRotated(double yaw, double pitch);

protected:
    void mousePressEvent(QMouseEvent* event) override {
        if (event->button() == Qt::LeftButton) {
            m_dragging = true;
            m_lastPos = event->pos();
            setCursor(Qt::ClosedHandCursor);
        }
    }

    void mouseMoveEvent(QMouseEvent* event) override {
        if (m_dragging && (event->buttons() & Qt::LeftButton)) {
            QPoint delta = event->pos() - m_lastPos;
            m_lastPos = event->pos();
            m_cfg.yawDeg += delta.x() * 0.5;
            m_cfg.pitchDeg = std::clamp(m_cfg.pitchDeg + delta.y() * 0.5, -80.0, 80.0);
            update();
            emit cameraRotated(m_cfg.yawDeg, m_cfg.pitchDeg);
        }
    }

    void mouseReleaseEvent(QMouseEvent* event) override {
        if (event->button() == Qt::LeftButton) {
            m_dragging = false;
            setCursor(Qt::OpenHandCursor);
        }
    }

    void paintEvent(QPaintEvent*) override {
        int w = std::max(1, width());
        int h = std::max(1, height());

        QImage frame(w, h, QImage::Format_RGB32);
        frame.fill(QColor("#222428").rgb());

        std::vector<double> zBuffer(static_cast<size_t>(w * h), std::numeric_limits<double>::infinity());

        double yawRad = m_cfg.yawDeg * M_PI / 180.0;
        double pitchRad = m_cfg.pitchDeg * M_PI / 180.0;
        double dist = m_cfg.camDistance;

        Vec3 target{ 0.0, 0.0, m_part.depthH * 0.45 };
        Vec3 eye{
            target.x + dist * std::cos(pitchRad) * std::cos(yawRad),
            target.y + dist * std::cos(pitchRad) * std::sin(yawRad),
            target.z + dist * std::sin(pitchRad)
        };

        Mat4 view = Mat4::lookAt(eye, target, { 0.0, 0.0, 1.0 });
        Mat4 proj = Mat4::perspective(45.0, static_cast<double>(w) / static_cast<double>(h), 10.0, 2000.0);
        Mat4 mvp = proj * view * m_cfg.modelMatrix;

        bool detNegative = (m_cfg.modelMatrix.determinant3x3() < 0.0);
        Vec3 lightNorm = m_cfg.lightDir.normalized();

        struct ScreenVert {
            double sx = 0.0;
            double sy = 0.0;
            double depth = 0.0;
        };

        auto projectToScreen = [&](const Vec3& worldPt, bool& ok) -> ScreenVert {
            Vec4 clip = mvp.multiply({ worldPt.x, worldPt.y, worldPt.z, 1.0 });
            if (std::abs(clip.w) < 1e-9) {
                ok = false;
                return {};
            }
            double ndcX = clip.x / clip.w;
            double ndcY = clip.y / clip.w;
            double ndcZ = clip.z / clip.w;
            ok = true;
            return {
                (ndcX * 0.5 + 0.5) * static_cast<double>(w),
                (1.0 - (ndcY * 0.5 + 0.5)) * static_cast<double>(h),
                ndcZ
            };
        };

        auto rasterizeTriangle = [&](const ScreenVert& a, const ScreenVert& b, const ScreenVert& c, const QColor& col) {
            int minX = std::max(0, static_cast<int>(std::floor(std::min({ a.sx, b.sx, c.sx }))));
            int maxX = std::min(w - 1, static_cast<int>(std::ceil(std::max({ a.sx, b.sx, c.sx }))));
            int minY = std::max(0, static_cast<int>(std::floor(std::min({ a.sy, b.sy, c.sy }))));
            int maxY = std::min(h - 1, static_cast<int>(std::ceil(std::max({ a.sy, b.sy, c.sy }))));

            double denom = (b.sy - c.sy) * (a.sx - c.sx) + (c.sx - b.sx) * (a.sy - c.sy);
            if (std::abs(denom) < 1e-12) return;

            QRgb rgbVal = col.rgb();
            for (int py = minY; py <= maxY; ++py) {
                QRgb* scan = reinterpret_cast<QRgb*>(frame.scanLine(py));
                for (int px = minX; px <= maxX; ++px) {
                    double cx = static_cast<double>(px) + 0.5;
                    double cy = static_cast<double>(py) + 0.5;

                    double w0 = ((b.sy - c.sy) * (cx - c.sx) + (c.sx - b.sx) * (cy - c.sy)) / denom;
                    double w1 = ((c.sy - a.sy) * (cx - c.sx) + (a.sx - c.sx) * (cy - c.sy)) / denom;
                    double w2 = 1.0 - w0 - w1;

                    if (w0 >= -1e-6 && w1 >= -1e-6 && w2 >= -1e-6) {
                        double zVal = w0 * a.depth + w1 * b.depth + w2 * c.depth;
                        size_t idx = static_cast<size_t>(py * w + px);
                        if (!m_cfg.useZBuffer || zVal < zBuffer[idx]) {
                            zBuffer[idx] = zVal;
                            scan[px] = rgbVal;
                        }
                    }
                }
            }
        };

        std::vector<Vec3> worldVerts;
        worldVerts.reserve(m_part.vertices.size());
        for (const auto& v : m_part.vertices) {
            worldVerts.push_back(m_cfg.modelMatrix.transformPoint(v));
        }

        for (const auto& tri : m_part.triangles) {
            const Vec3& p0 = worldVerts[static_cast<size_t>(tri.i0)];
            const Vec3& p1 = worldVerts[static_cast<size_t>(tri.i1)];
            const Vec3& p2 = worldVerts[static_cast<size_t>(tri.i2)];

            Vec3 n = (p1 - p0).cross(p2 - p0).normalized();
            if (detNegative) n = n * -1.0;

            Vec3 triCenter = (p0 + p1 + p2) * (1.0 / 3.0);
            Vec3 toCam = (eye - triCenter).normalized();

            if (m_cfg.backFaceCulling && n.dot(toCam) <= 0.0) {
                continue;
            }

            bool ok0 = false, ok1 = false, ok2 = false;
            ScreenVert s0 = projectToScreen(p0, ok0);
            ScreenVert s1 = projectToScreen(p1, ok1);
            ScreenVert s2 = projectToScreen(p2, ok2);
            if (!ok0 || !ok1 || !ok2) continue;

            double inten = MeshGenerator::lambertIntensity(n, lightNorm, 0.24);
            int rCol = static_cast<int>(std::clamp(std::round(52.0 * inten + 18.0), 0.0, 255.0));
            int gCol = static_cast<int>(std::clamp(std::round(152.0 * inten + 22.0), 0.0, 255.0));
            int bCol = static_cast<int>(std::clamp(std::round(219.0 * inten + 25.0), 0.0, 255.0));

            rasterizeTriangle(s0, s1, s2, QColor(rCol, gCol, bCol));
        }

        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing, true);
        p.drawImage(0, 0, frame);

        // Ребра сетки поверх заливки для наглядности триангуляции
        p.setPen(QPen(QColor(15, 25, 35, 110), 0.8));
        for (const auto& tri : m_part.triangles) {
            bool ok0 = false, ok1 = false, ok2 = false;
            ScreenVert s0 = projectToScreen(worldVerts[static_cast<size_t>(tri.i0)], ok0);
            ScreenVert s1 = projectToScreen(worldVerts[static_cast<size_t>(tri.i1)], ok1);
            ScreenVert s2 = projectToScreen(worldVerts[static_cast<size_t>(tri.i2)], ok2);
            if (ok0 && ok1 && ok2) {
                p.drawLine(QPointF(s0.sx, s0.sy), QPointF(s1.sx, s1.sy));
                p.drawLine(QPointF(s1.sx, s1.sy), QPointF(s2.sx, s2.sy));
                p.drawLine(QPointF(s2.sx, s2.sy), QPointF(s0.sx, s0.sy));
            }
        }

        // Отрисовка произвольной оси вращения P1P2
        if (m_cfg.showAxis) {
            bool o1 = false, o2 = false;
            ScreenVert a1 = projectToScreen(m_cfg.axisP1, o1);
            ScreenVert a2 = projectToScreen(m_cfg.axisP2, o2);
            if (o1 && o2) {
                p.setPen(QPen(QColor("#F39C12"), 2.4, Qt::DashLine));
                p.drawLine(QPointF(a1.sx, a1.sy), QPointF(a2.sx, a2.sy));
                p.setBrush(QColor("#F39C12"));
                p.drawEllipse(QPointF(a1.sx, a1.sy), 4, 4);
                p.drawEllipse(QPointF(a2.sx, a2.sy), 4, 4);
                p.setPen(QColor("#F39C12"));
                p.drawText(QPointF(a1.sx + 6, a1.sy - 4), "P1");
                p.drawText(QPointF(a2.sx + 6, a2.sy - 4), "P2");
            }
        }

        p.setPen(QColor("#DFE1E5"));
        p.drawText(QRect(8, 6, w - 16, 20), Qt::AlignLeft,
                   QString("Перспектива + Z-буфер + Ламберт (ЛКМ — облет, Yaw=%1°, Pitch=%2°)")
                       .arg(m_cfg.yawDeg, 0, 'f', 0).arg(m_cfg.pitchDeg, 0, 'f', 0));
    }

private:
    GeneratedPart m_part;
    RenderConfig m_cfg;
    bool m_dragging = false;
    QPoint m_lastPos;
};

class OrthoProjectionWidget final : public QWidget {
    Q_OBJECT
public:
    enum Plane { Oxy, Oxz, Oyz };

    explicit OrthoProjectionWidget(Plane plane, const QColor& lineColor, QWidget* parent = nullptr)
        : QWidget(parent), m_plane(plane), m_lineColor(lineColor) {
        setMinimumSize(260, 220);
    }

    void setScene(const GeneratedPart& part, const Mat4& modelMat) {
        m_part = part;
        m_model = modelMat;
        update();
    }

protected:
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing, true);

        p.fillRect(rect(), QColor("#222428"));

        int padL = 40, padR = 14, padT = 28, padB = 28;
        QRect plot(padL, padT, std::max(40, width() - padL - padR), std::max(40, height() - padT - padB));
        p.fillRect(plot, QColor("#272A2F"));

        double scale = std::min(plot.width(), plot.height()) / 260.0;
        QPointF center = plot.center();

        auto map2D = [&](const Vec3& pt) -> QPointF {
            double u = 0.0, v = 0.0;
            if (m_plane == Oxy) { u = pt.x; v = pt.y; }
            else if (m_plane == Oxz) { u = pt.x; v = pt.z - 35.0; }
            else { u = pt.y; v = pt.z - 35.0; }
            return QPointF(center.x() + u * scale, center.y() - v * scale);
        };

        // Сетка и оси
        p.setPen(QPen(QColor("#36393F"), 1));
        for (int g = -100; g <= 100; g += 50) {
            QPointF gx0 = map2D({ static_cast<double>(g), -110.0, -75.0 });
            QPointF gx1 = map2D({ static_cast<double>(g),  110.0, 145.0 });
            if (m_plane == Oxy) {
                p.drawLine(QPointF(gx0.x(), plot.top()), QPointF(gx0.x(), plot.bottom()));
                p.drawLine(QPointF(plot.left(), gx0.y()), QPointF(plot.right(), gx0.y()));
            } else {
                p.drawLine(QPointF(gx0.x(), plot.top()), QPointF(gx0.x(), plot.bottom()));
            }
            (void)gx1;
        }

        p.setPen(QPen(QColor("#7D828C"), 1.2));
        p.drawLine(QPointF(plot.left(), center.y()), QPointF(plot.right(), center.y()));
        p.drawLine(QPointF(center.x(), plot.top()), QPointF(center.x(), plot.bottom()));

        p.save();
        p.setClipRect(plot);
        p.setPen(QPen(m_lineColor, 1.1));

        std::vector<QPointF> projPts;
        projPts.reserve(m_part.vertices.size());
        for (const auto& v : m_part.vertices) {
            projPts.push_back(map2D(m_model.transformPoint(v)));
        }

        for (const auto& t : m_part.triangles) {
            const QPointF& a = projPts[static_cast<size_t>(t.i0)];
            const QPointF& b = projPts[static_cast<size_t>(t.i1)];
            const QPointF& c = projPts[static_cast<size_t>(t.i2)];
            p.drawLine(a, b);
            p.drawLine(b, c);
            p.drawLine(c, a);
        }
        p.restore();

        p.setPen(QPen(QColor("#4E5259"), 1));
        p.setBrush(Qt::NoBrush);
        p.drawRect(plot);

        QString title = (m_plane == Oxy) ? "Ортогональная проекция Oxy"
                      : (m_plane == Oxz) ? "Ортогональная проекция Oxz"
                                         : "Ортогональная проекция Oyz";
        p.setPen(QColor("#DFE1E5"));
        p.drawText(QRect(padL, 4, plot.width(), 20), Qt::AlignCenter, title);
    }

private:
    Plane m_plane;
    QColor m_lineColor;
    GeneratedPart m_part;
    Mat4 m_model = Mat4::identity();
};

// ============================================================================
// 4. ГЛАВНОЕ ОКНО ПРИЛОЖЕНИЯ (MainWindow)
// ============================================================================

class MainWindow final : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(QWidget* parent = nullptr)
        : QMainWindow(parent) {
        setWindowTitle("GearFlange3D Studio [C++17 / 4×4 Math Engine / Z-Buffer] — Лабораторная работа № 6");
        resize(1340, 820);

        applyDarkTheme();
        setupUi();
        generateBySeed();
    }

private slots:
    void generateBySeed() {
        m_part = MeshGenerator::generateFromSeed(m_seedSpin->value());
        recomputeTransformsAndRender();
    }

    void resetTransforms() {
        m_txSpin->setValue(0.0);
        m_tySpin->setValue(0.0);
        m_tzSpin->setValue(0.0);
        m_sxSpin->setValue(1.0);
        m_sySpin->setValue(1.0);
        m_szSpin->setValue(1.0);
        m_rotZSpin->setValue(0.0);
        m_axisAngleSpin->setValue(0.0);
        recomputeTransformsAndRender();
    }

    void recomputeTransformsAndRender() {
        double tx = m_txSpin->value();
        double ty = m_tySpin->value();
        double tz = m_tzSpin->value();

        double sx = m_sxSpin->value();
        double sy = m_sySpin->value();
        double sz = m_szSpin->value();

        double rzRad = m_rotZSpin->value() * M_PI / 180.0;
        double axisRad = m_axisAngleSpin->value() * M_PI / 180.0;

        Vec3 p1{ m_p1xSpin->value(), m_p1ySpin->value(), m_p1zSpin->value() };
        Vec3 p2{ m_p2xSpin->value(), m_p2ySpin->value(), m_p2zSpin->value() };

        Mat4 T = Mat4::translation(tx, ty, tz);
        Mat4 S = Mat4::scale(sx, sy, sz);
        Mat4 Rz = Mat4::rotationZ(rzRad);
        Mat4 Raxis = Mat4::rotationAxis(p1, p2, axisRad);

        // Цепочка преобразований: перенос -> масштаб -> поворот вокруг Oz -> поворот вокруг оси P1P2
        Mat4 modelMat = Raxis * Rz * S * T;

        // Проверка некоммутативности T * Rz vs Rz * T для наглядного анализа
        Mat4 tDemo = Mat4::translation(45.0, 25.0, 10.0);
        Mat4 rzDemo = Mat4::rotationZ(40.0 * M_PI / 180.0);
        double nonCommDiff = (tDemo * rzDemo - rzDemo * tDemo).frobeniusNorm();

        m_seedInfoLabel->setText(
            QString("Зубьев N=%1, Отверстие M=%2, H=%3\nЗакрутка=%4°, Конусность k=%5")
                .arg(m_part.teethN)
                .arg(m_part.holeSidesM)
                .arg(m_part.depthH, 0, 'f', 1)
                .arg(m_part.twistDeg, 0, 'f', 1)
                .arg(m_part.taperK, 0, 'f', 2)
        );

        m_topoLabel->setText(
            QString("V = %1,  E = %2,  F = %3\n"
                    "Эйлер-Пуанкаре: V - E + F = %4 (g=1)\n"
                    "Центр масс: (%5, %6, %7)\n"
                    "Площадь пов-сти: %8 ед²")
                .arg(m_part.V).arg(m_part.E).arg(m_part.F)
                .arg(m_part.eulerChi)
                .arg(m_part.centroid.x, 0, 'f', 1)
                .arg(m_part.centroid.y, 0, 'f', 1)
                .arg(m_part.centroid.z, 0, 'f', 1)
                .arg(m_part.surfaceArea, 0, 'f', 0)
        );

        m_matrixLabel->setText(modelMat.formatText());

        m_analysisEdit->setPlainText(
            QString("Анализ матричного конвейера 4×4 и освещения:\n"
                    "• det(S) = %1  |  det(Model) = %2\n"
                    "• Некоммутативность ||T(45,25,10)·Rz(40°) - Rz(40°)·T(45,25,10)||_F = %3\n"
                    "• Ось вращения P1(%4, %5, %6) -> P2(%7, %8, %9), угол = %10°\n"
                    "• Освещение: Flat Shading по Ламберту I = I_amb + (1 - I_amb)*max(0, N·L)\n"
                    "• Скрытие граней: Back-Face Culling + программный Z-буфер (32-bit/px)")
                .arg(S.determinant3x3(), 0, 'f', 2)
                .arg(modelMat.determinant3x3(), 0, 'f', 2)
                .arg(nonCommDiff, 0, 'f', 2)
                .arg(p1.x, 0, 'f', 0).arg(p1.y, 0, 'f', 0).arg(p1.z, 0, 'f', 0)
                .arg(p2.x, 0, 'f', 0).arg(p2.y, 0, 'f', 0).arg(p2.z, 0, 'f', 0)
                .arg(m_axisAngleSpin->value(), 0, 'f', 1)
        );

        RenderConfig cfg;
        cfg.modelMatrix = modelMat;
        cfg.axisP1 = p1;
        cfg.axisP2 = p2;
        cfg.showAxis = m_chkShowAxis->isChecked();
        cfg.backFaceCulling = m_chkBackFace->isChecked();
        cfg.useZBuffer = m_chkZBuffer->isChecked();
        cfg.lightDir = { m_lxSpin->value(), m_lySpin->value(), m_lzSpin->value() };
        cfg.yawDeg = m_yaw;
        cfg.pitchDeg = m_pitch;

        m_perspView->setScene(m_part, cfg);
        m_oxyView->setScene(m_part, modelMat);
        m_oxzView->setScene(m_part, modelMat);
        m_oyzView->setScene(m_part, modelMat);

        m_statusLabel->setText(
            QString("Статус C++: Сгенерирована сетка (Seed=%1), V=%2, E=%3, F=%4, V-E+F=%5. "
                    "Z-буфер: %6, Back-Face Culling: %7.")
                .arg(m_part.seed)
                .arg(m_part.V).arg(m_part.E).arg(m_part.F).arg(m_part.eulerChi)
                .arg(cfg.useZBuffer ? "Вкл" : "Выкл")
                .arg(cfg.backFaceCulling ? "Вкл" : "Выкл")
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
                font-size: 12px;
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
                padding: 6px 10px;
                font-weight: 600;
            }
            QPushButton:hover {
                background-color: #43474D;
            }
            QPushButton#BtnGen {
                background-color: #3574F0;
                border: 1px solid #4A85F6;
            }
            QPushButton#BtnGen:hover {
                background-color: #4682F5;
            }
            QSpinBox, QDoubleSpinBox {
                background-color: #1E1F22;
                color: #FFFFFF;
                border: 1px solid #4E5157;
                border-radius: 4px;
                padding: 2px 5px;
                max-width: 72px;
            }
            QTextEdit {
                background-color: #1E1F22;
                color: #D4D7DD;
                border: 1px solid #3C3F41;
                border-radius: 4px;
                font-family: "Consolas", "Courier New", monospace;
                font-size: 11px;
            }
        )");
    }

    void setupUi() {
        auto* central = new QWidget(this);
        setCentralWidget(central);

        auto* root = new QVBoxLayout(central);
        root->setContentsMargins(12, 12, 12, 12);
        root->setSpacing(10);

        auto* mainRow = new QHBoxLayout();
        mainRow->setSpacing(12);

        // Левая панель параметров Seed, матриц 4x4 и топологии
        auto* leftCard = new QFrame();
        leftCard->setObjectName("Card");
        leftCard->setFixedWidth(345);
        auto* leftLayout = new QVBoxLayout(leftCard);
        leftLayout->setContentsMargins(10, 10, 10, 10);
        leftLayout->setSpacing(6);

        auto* seedTitle = new QLabel("Параметры генератора (Seed)");
        seedTitle->setStyleSheet("color: #56A8F5; font-weight: bold;");

        auto* seedRow = new QHBoxLayout();
        m_seedSpin = new QSpinBox();
        m_seedSpin->setRange(-999999, 999999);
        m_seedSpin->setMaximumWidth(110);
        m_seedSpin->setValue(104);
        auto* btnGen = new QPushButton("Сгенерировать");
        btnGen->setObjectName("BtnGen");
        connect(btnGen, &QPushButton::clicked, this, &MainWindow::generateBySeed);
        seedRow->addWidget(new QLabel("Seed:"));
        seedRow->addWidget(m_seedSpin);
        seedRow->addWidget(btnGen);

        m_seedInfoLabel = new QLabel("");
        m_seedInfoLabel->setStyleSheet("color: #DFE1E5;");

        auto* topoTitle = new QLabel("Топология и характеристики сетки");
        topoTitle->setStyleSheet("color: #6AAB73; font-weight: bold;");
        m_topoLabel = new QLabel("");
        m_topoLabel->setStyleSheet("font-family: Consolas, monospace; font-size: 11px; color: #6AAB73;");

        auto* trGrid = new QGridLayout();
        trGrid->setSpacing(3);
        auto makeDbl = [&](double val, double minV, double maxV, double step) {
            auto* sp = new QDoubleSpinBox();
            sp->setRange(minV, maxV);
            sp->setSingleStep(step);
            sp->setDecimals(1);
            sp->setValue(val);
            connect(sp, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
                    this, [this](double) { recomputeTransformsAndRender(); });
            return sp;
        };

        m_txSpin = makeDbl(0.0, -200.0, 200.0, 5.0);
        m_tySpin = makeDbl(0.0, -200.0, 200.0, 5.0);
        m_tzSpin = makeDbl(0.0, -200.0, 200.0, 5.0);
        m_sxSpin = makeDbl(1.0, -3.0, 3.0, 0.25);
        m_sySpin = makeDbl(1.0, -3.0, 3.0, 0.25);
        m_szSpin = makeDbl(1.0, -3.0, 3.0, 0.25);
        m_rotZSpin = makeDbl(0.0, -360.0, 360.0, 5.0);
        m_axisAngleSpin = makeDbl(0.0, -360.0, 360.0, 5.0);

        m_p1xSpin = makeDbl(-60.0, -200.0, 200.0, 10.0);
        m_p1ySpin = makeDbl(-40.0, -200.0, 200.0, 10.0);
        m_p1zSpin = makeDbl(0.0, -200.0, 200.0, 10.0);
        m_p2xSpin = makeDbl(60.0, -200.0, 200.0, 10.0);
        m_p2ySpin = makeDbl(40.0, -200.0, 200.0, 10.0);
        m_p2zSpin = makeDbl(65.0, -200.0, 200.0, 10.0);

        m_lxSpin = makeDbl(0.50, -2.0, 2.0, 0.1);
        m_lySpin = makeDbl(0.50, -2.0, 2.0, 0.1);
        m_lzSpin = makeDbl(0.85, -2.0, 2.0, 0.1);

        trGrid->addWidget(new QLabel("Сдвиг T:"), 0, 0);
        trGrid->addWidget(m_txSpin, 0, 1);
        trGrid->addWidget(m_tySpin, 0, 2);
        trGrid->addWidget(m_tzSpin, 0, 3);

        trGrid->addWidget(new QLabel("Масштаб S:"), 1, 0);
        trGrid->addWidget(m_sxSpin, 1, 1);
        trGrid->addWidget(m_sySpin, 1, 2);
        trGrid->addWidget(m_szSpin, 1, 3);

        trGrid->addWidget(new QLabel("Поворот Oz / Ось:"), 2, 0);
        trGrid->addWidget(m_rotZSpin, 2, 1);
        trGrid->addWidget(new QLabel("Угол P1P2:"), 2, 2);
        trGrid->addWidget(m_axisAngleSpin, 2, 3);

        trGrid->addWidget(new QLabel("P1(x,y,z):"), 3, 0);
        trGrid->addWidget(m_p1xSpin, 3, 1);
        trGrid->addWidget(m_p1ySpin, 3, 2);
        trGrid->addWidget(m_p1zSpin, 3, 3);

        trGrid->addWidget(new QLabel("P2(x,y,z):"), 4, 0);
        trGrid->addWidget(m_p2xSpin, 4, 1);