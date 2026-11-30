#include <QApplication>
#include <QMainWindow>
#include <QWidget>
#include <QSlider>
#include <QSpinBox>
#include <QDoubleSpinBox>
#include <QLabel>
#include <QFrame>
#include <QColor>
#include <QImage>
#include <QVector>
#include <QRect>
#include <QString>
#include <QStringList>
#include <QPainter>
#include <QMouseEvent>
#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QGridLayout>
#include <QSignalBlocker>
#include <QStyleFactory>

#include <algorithm>
#include <cmath>

// ============================================================================
// 1. МАТЕМАТИЧЕСКОЕ ЯДРО (ColorMath)
// ============================================================================

struct RGB {
    int r = 0; // [0..255]
    int g = 0; // [0..255]
    int b = 0; // [0..255]
};

struct XYZ {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

struct LAB {
    double L = 0.0; // [0..100]
    double a = 0.0; // [-128..127]
    double b = 0.0; // [-128..127]
};

struct CMYK {
    double c = 0.0; // [0..100] (%)
    double m = 0.0; // [0..100] (%)
    double y = 0.0; // [0..100] (%)
    double k = 0.0; // [0..100] (%)
};

struct ConversionResult {
    RGB rgb;
    XYZ xyz;
    LAB lab;
    CMYK cmyk;

    bool outOfGamut = false;
    bool rClipped = false;
    bool gClipped = false;
    bool bClipped = false;

    double rawR = 0.0;
    double rawG = 0.0;
    double rawB = 0.0;
    double rawR_lin = 0.0;
    double rawG_lin = 0.0;
    double rawB_lin = 0.0;

    QString warningMsg;
};

class ColorMath {
public:
    // Белая точка D65 (стандартный наблюдатель 2°)
    static constexpr double Xn = 0.95047;
    static constexpr double Yn = 1.00000;
    static constexpr double Zn = 1.08883;

    // Константы CIE LAB
    static constexpr double eps   = 216.0 / 24389.0; // ~0.008856
    static constexpr double kappa = 24389.0 / 27.0;  // ~903.3

    static XYZ rgbToXyz(const RGB& rgb) {
        auto linearize = [](int channel) -> double {
            double c = std::clamp(channel, 0, 255) / 255.0;
            return (c <= 0.04045) ? (c / 12.92) : std::pow((c + 0.055) / 1.055, 2.4);
        };

        double r_lin = linearize(rgb.r);
        double g_lin = linearize(rgb.g);
        double b_lin = linearize(rgb.b);

        // Матрица IEC 61966-2-1 (sRGB D65 -> XYZ)
        XYZ xyz;
        xyz.x = 0.4124564 * r_lin + 0.3575761 * g_lin + 0.1804375 * b_lin;
        xyz.y = 0.2126729 * r_lin + 0.7151522 * g_lin + 0.0721750 * b_lin;
        xyz.z = 0.0193339 * r_lin + 0.1191920 * g_lin + 0.9503041 * b_lin;
        return xyz;
    }

    static LAB xyzToLab(const XYZ& xyz) {
        auto f = [](double t) -> double {
            return (t > eps) ? std::cbrt(t) : ((kappa * t + 16.0) / 116.0);
        };

        double xr = xyz.x / Xn;
        double yr = xyz.y / Yn;
        double zr = xyz.z / Zn;

        double fx = f(xr);
        double fy = f(yr);
        double fz = f(zr);

        LAB lab;
        lab.L = 116.0 * fy - 16.0;
        lab.a = 500.0 * (fx - fy);
        lab.b = 200.0 * (fy - fz);
        return lab;
    }

    static XYZ labToXyz(const LAB& lab) {
        double fy = (lab.L + 16.0) / 116.0;
        double fx = lab.a / 500.0 + fy;
        double fz = fy - lab.b / 200.0;

        double fx3 = fx * fx * fx;
        double fz3 = fz * fz * fz;

        double xr = (fx3 > eps) ? fx3 : ((116.0 * fx - 16.0) / kappa);
        double yr = (lab.L > kappa * eps) ? std::pow((lab.L + 16.0) / 116.0, 3) : (lab.L / kappa);
        double zr = (fz3 > eps) ? fz3 : ((116.0 * fz - 16.0) / kappa);

        XYZ xyz;
        xyz.x = xr * Xn;
        xyz.y = yr * Yn;
        xyz.z = zr * Zn;
        return xyz;
    }

    static CMYK rgbToCmyk(const RGB& rgb) {
        double r = std::clamp(rgb.r, 0, 255) / 255.0;
        double g = std::clamp(rgb.g, 0, 255) / 255.0;
        double b = std::clamp(rgb.b, 0, 255) / 255.0;

        double k = 1.0 - std::max({r, g, b});

        CMYK cmyk;
        if (k >= 1.0 - 1e-9) {
            cmyk.c = 0.0;
            cmyk.m = 0.0;
            cmyk.y = 0.0;
            cmyk.k = 100.0;
        } else {
            double denom = 1.0 - k;
            cmyk.c = ((1.0 - r - k) / denom) * 100.0;
            cmyk.m = ((1.0 - g - k) / denom) * 100.0;
            cmyk.y = ((1.0 - b - k) / denom) * 100.0;
            cmyk.k = k * 100.0;
        }
        return cmyk;
    }

    static RGB cmykToRgb(const CMYK& cmyk) {
        double c = std::clamp(cmyk.c, 0.0, 100.0) / 100.0;
        double m = std::clamp(cmyk.m, 0.0, 100.0) / 100.0;
        double y = std::clamp(cmyk.y, 0.0, 100.0) / 100.0;
        double k = std::clamp(cmyk.k, 0.0, 100.0) / 100.0;

        RGB rgb;
        rgb.r = static_cast<int>(std::round(255.0 * (1.0 - c) * (1.0 - k)));
        rgb.g = static_cast<int>(std::round(255.0 * (1.0 - m) * (1.0 - k)));
        rgb.b = static_cast<int>(std::round(255.0 * (1.0 - y) * (1.0 - k)));
        return rgb;
    }

    static ConversionResult fromRgb(const RGB& rgb) {
        ConversionResult res;
        res.rgb.r = std::clamp(rgb.r, 0, 255);
        res.rgb.g = std::clamp(rgb.g, 0, 255);
        res.rgb.b = std::clamp(rgb.b, 0, 255);
        res.xyz   = rgbToXyz(res.rgb);
        res.lab   = xyzToLab(res.xyz);
        res.cmyk  = rgbToCmyk(res.rgb);
        return res;
    }

    static ConversionResult fromLab(const LAB& lab) {
        ConversionResult res;
        res.lab = lab;
        res.xyz = labToXyz(lab);

        // Обратная матрица XYZ -> линейный sRGB (D65)
        double r_lin =  3.2404542 * res.xyz.x - 1.5371385 * res.xyz.y - 0.4985314 * res.xyz.z;
        double g_lin = -0.9692660 * res.xyz.x + 1.8760108 * res.xyz.y + 0.0415560 * res.xyz.z;
        double b_lin =  0.0556434 * res.xyz.x - 0.2040259 * res.xyz.y + 1.0572252 * res.xyz.z;

        res.rawR_lin = r_lin;
        res.rawG_lin = g_lin;
        res.rawB_lin = b_lin;

        auto rawTo255 = [](double c) -> double {
            double sign = (c < 0.0) ? -1.0 : 1.0;
            double absC = std::abs(c);
            double s = (absC <= 0.0031308) ? (12.92 * absC) : (1.055 * std::pow(absC, 1.0 / 2.4) - 0.055);
            return sign * s * 255.0;
        };
        res.rawR = rawTo255(r_lin);
        res.rawG = rawTo255(g_lin);
        res.rawB = rawTo255(b_lin);

        constexpr double tol = 1e-6;
        res.rClipped = (r_lin < -tol || r_lin > 1.0 + tol);
        res.gClipped = (g_lin < -tol || g_lin > 1.0 + tol);
        res.bClipped = (b_lin < -tol || b_lin > 1.0 + tol);
        res.outOfGamut = res.rClipped || res.gClipped || res.bClipped;

        auto gammaEncode = [](double c) -> int {
            c = std::clamp(c, 0.0, 1.0);
            double s = (c <= 0.0031308) ? (12.92 * c) : (1.055 * std::pow(c, 1.0 / 2.4) - 0.055);
            return static_cast<int>(std::round(s * 255.0));
        };

        res.rgb.r = gammaEncode(r_lin);
        res.rgb.g = gammaEncode(g_lin);
        res.rgb.b = gammaEncode(b_lin);
        res.cmyk  = rgbToCmyk(res.rgb);

        if (res.outOfGamut) {
            QStringList details;
            if (res.rClipped)
                details << QString("R_lin = %1 → R = %2").arg(r_lin, 0, 'f', 4).arg(res.rgb.r);
            if (res.gClipped)
                details << QString("G_lin = %1 → G = %2").arg(g_lin, 0, 'f', 4).arg(res.rgb.g);
            if (res.bClipped)
                details << QString("B_lin = %1 → B = %2").arg(b_lin, 0, 'f', 4).arg(res.rgb.b);

            res.warningMsg = QString("Координата LAB(%1, %2, %3) выходит за границы охвата sRGB: %4.")
                                 .arg(lab.L, 0, 'f', 2)
                                 .arg(lab.a, 0, 'f', 2)
                                 .arg(lab.b, 0, 'f', 2)
                                 .arg(details.join("; "));
        }

        return res;
    }

    static ConversionResult fromCmyk(const CMYK& cmyk) {
        RGB rgb = cmykToRgb(cmyk);
        ConversionResult res = fromRgb(rgb);
        res.cmyk = cmyk;
        return res;
    }
};

// ============================================================================
// 2. ИНТЕРАКТИВНЫЙ ВИДЖЕТ ПАЛИТРЫ (ColorPaletteWidget)
// ============================================================================

class ColorPaletteWidget : public QWidget {
    Q_OBJECT
public:
    explicit ColorPaletteWidget(QWidget* parent = nullptr)
        : QWidget(parent) {
        setMinimumSize(240, 210);
        setCursor(Qt::CrossCursor);

        m_swatches = {
            QColor("#E74C3C"), // Красный
            QColor("#E67E22"), // Оранжевый
            QColor("#F1C40F"), // Желтый
            QColor("#2ECC71"), // Зеленый
            QColor("#1ABC9C"), // Бирюзовый
            QColor("#3498DB"), // Лазурный (#3498DB)
            QColor("#9B59B6"), // Фиолетовый
            QColor("#34495E")  // Темно-сланцевый
        };
    }

    void setSelectedColor(const QColor& color) {
        float h = 0.0f, s = 0.0f, v = 0.0f;
        color.getHsvF(&h, &s, &v);
        if (h >= 0.0f) m_hue = h;
        m_sat = s;
        m_val = v;
        update();
    }

signals:
    void colorPicked(const QColor& color);

protected:
    void resizeEvent(QResizeEvent* event) override {
        QWidget::resizeEvent(event);
        rebuildSpectrumCache();
    }

    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing, true);

        QRect spec = spectrumRect();
        if (m_spectrumCache.size() != spec.size()) {
            rebuildSpectrumCache();
        }
        p.drawImage(spec.topLeft(), m_spectrumCache);

        p.setPen(QPen(QColor("#45494E"), 1));
        p.drawRect(spec.adjusted(0, 0, -1, -1));

        // Маркер выбранного цвета
        int mx = static_cast<int>(m_hue * (spec.width() - 1));
        double normV = std::clamp((1.0 - m_val) / 0.75, 0.0, 1.0);
        int my = static_cast<int>(normV * (spec.height() - 1));

        p.setPen(QPen(Qt::white, 2.5));
        p.setBrush(QColor::fromHsvF(m_hue, m_sat, m_val));
        p.drawEllipse(QPoint(mx, my), 6, 6);

        p.setPen(QPen(Qt::black, 1));
        p.setBrush(Qt::NoBrush);
        p.drawEllipse(QPoint(mx, my), 7, 7);

        // Отрисовка образцов (swatches)
        QVector<QRect> rects = swatchRects();
        for (int i = 0; i < rects.size(); ++i) {
            p.setPen(QPen(QColor("#5A5E63"), 1));
            p.setBrush(m_swatches[i]);
            p.drawRoundedRect(rects[i], 3, 3);
        }
    }

    void mousePressEvent(QMouseEvent* event) override {
        if (event->button() != Qt::LeftButton) return;

        QVector<QRect> rects = swatchRects();
        for (int i = 0; i < rects.size(); ++i) {
            if (rects[i].contains(event->pos())) {
                setSelectedColor(m_swatches[i]);
                emit colorPicked(m_swatches[i]);
                return;
            }
        }
        handleMouseAt(event->pos());
    }

    void mouseMoveEvent(QMouseEvent* event) override {
        if (event->buttons() & Qt::LeftButton) {
            handleMouseAt(event->pos());
        }
    }

private:
    QRect spectrumRect() const {
        return QRect(0, 0, width(), std::max(40, height() - 36));
    }

    QVector<QRect> swatchRects() const {
        QVector<QRect> rects;
        int count = m_swatches.size();
        int gap = 6;
        int y = height() - 26;
        int h = 24;
        int w = (width() - gap * (count - 1)) / count;
        for (int i = 0; i < count; ++i) {
            rects.append(QRect(i * (w + gap), y, w, h));
        }
        return rects;
    }

    void rebuildSpectrumCache() {
        QRect r = spectrumRect();
        if (r.width() <= 0 || r.height() <= 0) return;

        m_spectrumCache = QImage(r.size(), QImage::Format_RGB32);
        for (int y = 0; y < r.height(); ++y) {
            double v = 1.0 - (static_cast<double>(y) / std::max(1, r.height() - 1)) * 0.75;
            QRgb* line = reinterpret_cast<QRgb*>(m_spectrumCache.scanLine(y));
            for (int x = 0; x < r.width(); ++x) {
                double h = static_cast<double>(x) / std::max(1, r.width() - 1);
                QColor c = QColor::fromHsvF(std::clamp(h, 0.0, 0.9999), 0.90, std::clamp(v, 0.0, 1.0));
                line[x] = c.rgb();
            }
        }
    }

    void handleMouseAt(const QPoint& pos) {
        QRect spec = spectrumRect();
        if (spec.contains(pos)) {
            m_hue = std::clamp(static_cast<double>(pos.x()) / std::max(1, spec.width() - 1), 0.0, 0.9999);
            m_val = std::clamp(1.0 - (static_cast<double>(pos.y()) / std::max(1, spec.height() - 1)) * 0.75, 0.0, 1.0);
            m_sat = 0.90;
            update();
            emit colorPicked(QColor::fromHsvF(m_hue, m_sat, m_val));
        }
    }

    QImage m_spectrumCache;
    QVector<QColor> m_swatches;
    double m_hue = 204.0 / 360.0;
    double m_sat = 0.76;
    double m_val = 0.86;
};

// ============================================================================
// 3. ГЛАВНОЕ ОКНО ПРИЛОЖЕНИЯ (MainWindow)
// ============================================================================

class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(QWidget* parent = nullptr)
        : QMainWindow(parent) {
        setWindowTitle("ColorModelsConverter v1.0 [C++17 / Qt 6.5] — Вариант 1: RGB ↔ LAB ↔ CMYK");
        resize(1120, 680);

        applyDarkTheme();
        setupUi();

        // Стартовый эталонный цвет из отчета: RGB(52, 152, 219) -> #3498DB
        ConversionResult initRes = ColorMath::fromRgb({52, 152, 219});
        updateAllUi(initRes, "RGB");
    }

private slots:
    void onRgbChanged() {
        if (m_isUpdating) return;
        RGB rgb{ m_rSpin->value(), m_gSpin->value(), m_bSpin->value() };
        updateAllUi(ColorMath::fromRgb(rgb), "RGB");
    }

    void onLabChanged() {
        if (m_isUpdating) return;
        LAB lab{ m_lSpin->value(), m_aSpin->value(), m_bLabSpin->value() };
        updateAllUi(ColorMath::fromLab(lab), "LAB");
    }

    void onCmykChanged() {
        if (m_isUpdating) return;
        CMYK cmyk{ m_cSpin->value(), m_mSpin->value(), m_ySpin->value(), m_kSpin->value() };
        updateAllUi(ColorMath::fromCmyk(cmyk), "CMYK");
    }

    void onPaletteColorPicked(const QColor& color) {
        if (m_isUpdating) return;
        RGB rgb{ color.red(), color.green(), color.blue() };
        updateAllUi(ColorMath::fromRgb(rgb), "Palette");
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
            QSpinBox, QDoubleSpinBox {
                background-color: #1E1F22;
                color: #FFFFFF;
                border: 1px solid #4E5157;
                border-radius: 4px;
                padding: 4px 8px;
                min-width: 96px;
                font-weight: 600;
            }
            QSpinBox:focus, QDoubleSpinBox:focus {
                border: 1px solid #3574F0;
            }
        )");
    }

    QString makeSliderStyle(const QString& chunkColor) const {
        return QString(R"(
            QSlider::groove:horizontal {
                height: 8px;
                background: #1E1F22;
                border: 1px solid #3C3F41;
                border-radius: 4px;
            }
            QSlider::sub-page:horizontal {
                background: %1;
                border-radius: 4px;
            }
            QSlider::handle:horizontal {
                background: #FFFFFF;
                border: 2px solid #2B2D30;
                width: 16px;
                height: 16px;
                margin: -5px 0;
                border-radius: 9px;
            }
        )").arg(chunkColor);
    }

    void setupUi() {
        auto* central = new QWidget(this);
        setCentralWidget(central);

        auto* rootLayout = new QVBoxLayout(central);
        rootLayout->setContentsMargins(16, 16, 16, 16);
        rootLayout->setSpacing(14);

        auto* topColumns = new QHBoxLayout();
        topColumns->setSpacing(14);

        // ================= ЛЕВАЯ КОЛОНКА (Предпросмотр + Палитра) =================
        auto* leftCol = new QVBoxLayout();
        leftCol->setSpacing(14);

        m_previewCard = new QFrame();
        m_previewCard->setObjectName("Card");
        auto* previewLayout = new QVBoxLayout(m_previewCard);
        previewLayout->setContentsMargins(14, 12, 14, 12);
        previewLayout->setSpacing(10);

        m_previewHeaderLabel = new QLabel("Текущий цвет (Preview)");
        m_previewHeaderLabel->setStyleSheet("color: #B4B8BF; font-weight: 600;");

        m_colorSwatchLabel = new QLabel("HEX: #3498DB");
        m_colorSwatchLabel->setAlignment(Qt::AlignCenter);
        m_colorSwatchLabel->setMinimumHeight(96);
        m_colorSwatchLabel->setStyleSheet(
            "background-color: #3498DB; color: #FFFFFF; font-size: 16px; "
            "font-weight: bold; border: 1px solid #FFFFFF; border-radius: 4px;"
        );

        m_gamutStatusLabel = new QLabel("Статус: В пределах цветового охвата sRGB");
        m_gamutStatusLabel->setStyleSheet("color: #6AAB73; font-weight: 600;");

        previewLayout->addWidget(m_previewHeaderLabel);
        previewLayout->addWidget(m_colorSwatchLabel);
        previewLayout->addWidget(m_gamutStatusLabel);

        auto* paletteCard = new QFrame();
        paletteCard->setObjectName("Card");
        auto* paletteLayout = new QVBoxLayout(paletteCard);
        paletteLayout->setContentsMargins(14, 12, 14, 12);
        paletteLayout->setSpacing(10);

        auto* paletteTitle = new QLabel("Интерактивная палитра (HSV-спектр и образцы)");
        paletteTitle->setStyleSheet("color: #B4B8BF; font-weight: 600;");

        m_paletteWidget = new ColorPaletteWidget();
        connect(m_paletteWidget, &ColorPaletteWidget::colorPicked,
                this, &MainWindow::onPaletteColorPicked);

        paletteLayout->addWidget(paletteTitle);
        paletteLayout->addWidget(m_paletteWidget, 1);

        leftCol->addWidget(m_previewCard);
        leftCol->addWidget(paletteCard, 1);

        // ================= ПРАВАЯ КОЛОНКА (RGB, LAB, CMYK) =================
        auto* rightCol = new QVBoxLayout();
        rightCol->setSpacing(12);

        // --- Панель 1: RGB ---
        auto* rgbCard = new QFrame();
        rgbCard->setObjectName("Card");
        auto* rgbGrid = new QGridLayout(rgbCard);
        rgbGrid->setContentsMargins(14, 10, 14, 12);
        rgbGrid->setHorizontalSpacing(12);
        rgbGrid->setVerticalSpacing(8);

        m_rgbGroupTitle = new QLabel("Модель 1: RGB (sRGB D65, 0..255)");
        m_rgbGroupTitle->setStyleSheet("color: #56A8F5; font-size: 14px; font-weight: bold;");
        rgbGrid->addWidget(m_rgbGroupTitle, 0, 0, 1, 3);

        auto addRgbRow = [&](int row, QLabel*& nameLbl, const QString& text,
                             QSlider*& slider, QSpinBox*& spin, const QString& color) {
            nameLbl = new QLabel(text);
            nameLbl->setMinimumWidth(145);

            slider = new QSlider(Qt::Horizontal);
            slider->setRange(0, 255);
            slider->setStyleSheet(makeSliderStyle(color));

            spin = new QSpinBox();
            spin->setRange(0, 255);

            connect(slider, &QSlider::valueChanged, this, [this, spin](int v) {
                if (m_isUpdating) return;
                {
                    QSignalBlocker b(spin);
                    spin->setValue(v);
                }
                onRgbChanged();
            });
            connect(spin, QOverload<int>::of(&QSpinBox::valueChanged), this, [this, slider](int v) {
                if (m_isUpdating) return;
                {
                    QSignalBlocker b(slider);
                    slider->setValue(v);
                }
                onRgbChanged();
            });

            rgbGrid->addWidget(nameLbl, row, 0);
            rgbGrid->addWidget(slider,  row, 1);
            rgbGrid->addWidget(spin,    row, 2);
        };

        QLabel* gName = nullptr;
        QLabel* bName = nullptr;
        addRgbRow(1, m_rNameLabel, "R (Red):",   m_rSlider, m_rSpin, "#E74C3C");
        addRgbRow(2, gName,        "G (Green):", m_gSlider, m_gSpin, "#2ECC71");
        addRgbRow(3, bName,        "B (Blue):",  m_bSlider, m_bSpin, "#3498DB");

        m_rClippedInfoLabel = new QLabel("");
        m_rClippedInfoLabel->setStyleSheet("color: #F39C12; font-size: 11px;");
        m_rClippedInfoLabel->hide();
        rgbGrid->addWidget(m_rClippedInfoLabel, 4, 0, 1, 3);

        // --- Панель 2: CIE LAB ---
        auto* labCard = new QFrame();
        labCard->setObjectName("Card");
        auto* labGrid = new QGridLayout(labCard);
        labGrid->setContentsMargins(14, 10, 14, 12);
        labGrid->setHorizontalSpacing(12);
        labGrid->setVerticalSpacing(8);

        auto* labTitle = new QLabel("Модель 2: CIE LAB (D65 Observer 2°)");
        labTitle->setStyleSheet("color: #56A8F5; font-size: 14px; font-weight: bold;");
        labGrid->addWidget(labTitle, 0, 0, 1, 3);

        auto addLabRow = [&](int row, const QString& text, double minV, double maxV,
                             QSlider*& slider, QDoubleSpinBox*& spin, const QString& color) {
            auto* lbl = new QLabel(text);
            lbl->setMinimumWidth(145);

            slider = new QSlider(Qt::Horizontal);
            slider->setRange(static_cast<int>(std::round(minV * 100.0)),
                             static_cast<int>(std::round(maxV * 100.0)));
            slider->setStyleSheet(makeSliderStyle(color));

            spin = new QDoubleSpinBox();
            spin->setRange(minV, maxV);
            spin->setDecimals(2);
            spin->setSingleStep(0.5);

            connect(slider, &QSlider::valueChanged, this, [this, spin](int v) {
                if (m_isUpdating) return;
                {
                    QSignalBlocker b(spin);
                    spin->setValue(v / 100.0);
                }
                onLabChanged();
            });
            connect(spin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this, slider](double v) {
                if (m_isUpdating) return;
                {
                    QSignalBlocker b(slider);
                    slider->setValue(static_cast<int>(std::round(v * 100.0)));
                }
                onLabChanged();
            });

            labGrid->addWidget(lbl,    row, 0);
            labGrid->addWidget(slider, row, 1);
            labGrid->addWidget(spin,   row, 2);
        };

        addLabRow(1, "L* (Lightness):",   0.0, 100.0, m_lSlider,    m_lSpin,    "#ECF0F1");
        addLabRow(2, "a* (-128..127):", -128.0, 127.0, m_aSlider,    m_aSpin,    "#1ABC9C");
        addLabRow(3, "b* (-128..127):", -128.0, 127.0, m_bLabSlider, m_bLabSpin, "#3498DB");

        // --- Панель 3: CMYK ---
        auto* cmykCard = new QFrame();
        cmykCard->setObjectName("Card");
        auto* cmykGrid = new QGridLayout(cmykCard);
        cmykGrid->setContentsMargins(14, 10, 14, 12);
        cmykGrid->setHorizontalSpacing(12);
        cmykGrid->setVerticalSpacing(8);

        auto* cmykTitle = new QLabel("Модель 3: CMYK (Substractive, %)");
        cmykTitle->setStyleSheet("color: #56A8F5; font-size: 14px; font-weight: bold;");
        cmykGrid->addWidget(cmykTitle, 0, 0, 1, 3);

        auto addCmykRow = [&](int row, const QString& text,
                              QSlider*& slider, QDoubleSpinBox*& spin, const QString& color) {
            auto* lbl = new QLabel(text);
            lbl->setMinimumWidth(145);

            slider = new QSlider(Qt::Horizontal);
            slider->setRange(0, 1000); // шаг 0.1%
            slider->setStyleSheet(makeSliderStyle(color));

            spin = new QDoubleSpinBox();
            spin->setRange(0.0, 100.0);
            spin->setDecimals(1);
            spin->setSingleStep(0.5);
            spin->setSuffix("%");

            connect(slider, &QSlider::valueChanged, this, [this, spin](int v) {
                if (m_isUpdating) return;
                {
                    QSignalBlocker b(spin);
                    spin->setValue(v / 10.0);
                }
                onCmykChanged();
            });
            connect(spin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this, slider](double v) {
                if (m_isUpdating) return;
                {
                    QSignalBlocker b(slider);
                    slider->setValue(static_cast<int>(std::round(v * 10.0)));
                }
                onCmykChanged();
            });

            cmykGrid->addWidget(lbl,    row, 0);
            cmykGrid->addWidget(slider, row, 1);
            cmykGrid->addWidget(spin,   row, 2);
        };

        addCmykRow(1, "C (Cyan):",      m_cSlider, m_cSpin, "#00BCD4");
        addCmykRow(2, "M (Magenta):",   m_mSlider, m_mSpin, "#E91E63");
        addCmykRow(3, "Y (Yellow):",    m_ySlider, m_ySpin, "#F1C40F");
        addCmykRow(4, "K (Key/Black):", m_kSlider, m_kSpin, "#95A5A6");

        rightCol->addWidget(rgbCard);
        rightCol->addWidget(labCard);
        rightCol->addWidget(cmykCard);

        topColumns->addLayout(leftCol, 4);
        topColumns->addLayout(rightCol, 7);

        // ================= НИЖНИЙ ЖУРНАЛ ВЫЧИСЛЕНИЙ =================
        m_logFrame = new QFrame();
        m_logFrame->setStyleSheet(
            "background-color: #232D26; border: 1px solid #3D6E49; border-radius: 6px;"
        );
        auto* logLayout = new QVBoxLayout(m_logFrame);
        logLayout->setContentsMargins(14, 10, 14, 10);
        logLayout->setSpacing(4);

        m_logTitleLabel = new QLabel("Журнал вычислений (C++ Core Engine):");
        m_logTitleLabel->setStyleSheet("color: #6AAB73; font-weight: bold; border: none;");

        m_logTextLabel = new QLabel("");
        m_logTextLabel->setWordWrap(true);
        m_logTextLabel->setStyleSheet("color: #DFE1E5; border: none;");

        logLayout->addWidget(m_logTitleLabel);
        logLayout->addWidget(m_logTextLabel);

        rootLayout->addLayout(topColumns, 1);
        rootLayout->addWidget(m_logFrame);
    }

    void updateAllUi(const ConversionResult& res, const QString& sourceTag) {
        m_isUpdating = true;

        QSignalBlocker b1(m_rSlider), b2(m_gSlider), b3(m_bSlider);
        QSignalBlocker b4(m_rSpin),   b5(m_gSpin),   b6(m_bSpin);
        QSignalBlocker b7(m_lSlider), b8(m_aSlider), b9(m_bLabSlider);
        QSignalBlocker b10(m_lSpin),  b11(m_aSpin),  b12(m_bLabSpin);
        QSignalBlocker b13(m_cSlider), b14(m_mSlider), b15(m_ySlider), b16(m_kSlider);
        QSignalBlocker b17(m_cSpin),   b18(m_mSpin),   b19(m_ySpin),   b20(m_kSpin);

        // RGB
        m_rSlider->setValue(res.rgb.r);
        m_gSlider->setValue(res.rgb.g);
        m_bSlider->setValue(res.rgb.b);
        m_rSpin->setValue(res.rgb.r);
        m_gSpin->setValue(res.rgb.g);
        m_bSpin->setValue(res.rgb.b);

        // LAB
        m_lSlider->setValue(static_cast<int>(std::round(res.lab.L * 100.0)));
        m_aSlider->setValue(static_cast<int>(std::round(res.lab.a * 100.0)));
        m_bLabSlider->setValue(static_cast<int>(std::round(res.lab.b * 100.0)));
        m_lSpin->setValue(res.lab.L);
        m_aSpin->setValue(res.lab.a);
        m_bLabSpin->setValue(res.lab.b);

        // CMYK
        m_cSlider->setValue(static_cast<int>(std::round(res.cmyk.c * 10.0)));
        m_mSlider->setValue(static_cast<int>(std::round(res.cmyk.m * 10.0)));
        m_ySlider->setValue(static_cast<int>(std::round(res.cmyk.y * 10.0)));
        m_kSlider->setValue(static_cast<int>(std::round(res.cmyk.k * 10.0)));
        m_cSpin->setValue(res.cmyk.c);
        m_mSpin->setValue(res.cmyk.m);
        m_ySpin->setValue(res.cmyk.y);
        m_kSpin->setValue(res.cmyk.k);

        // Палитра
        QColor qcol(res.rgb.r, res.rgb.g, res.rgb.b);
        if (sourceTag != "Palette") {
            m_paletteWidget->setSelectedColor(qcol);
        }

        QString hexStr = qcol.name().toUpper();
        QString textColor = (res.lab.L > 65.0) ? "#111111" : "#FFFFFF";
        m_colorSwatchLabel->setStyleSheet(
            QString("background-color: %1; color: %2; font-size: 16px; "
                    "font-weight: bold; border: 1px solid #FFFFFF; border-radius: 4px;")
                .arg(hexStr, textColor)
        );

        if (res.outOfGamut) {
            m_colorSwatchLabel->setText(QString("HEX: %1 (Clipped)").arg(hexStr));
            m_previewCard->setStyleSheet("QFrame#Card { background-color: #26282B; border: 1px solid #E67E22; border-radius: 6px; }");
            m_previewHeaderLabel->setText("Текущий цвет (После Clamping)");
            m_previewHeaderLabel->setStyleSheet("color: #F39C12; font-weight: 600;");

            QStringList clippedNames;
            if (res.rClipped) clippedNames << "R";
            if (res.gClipped) clippedNames << "G";
            if (res.bClipped) clippedNames << "B";

            m_gamutStatusLabel->setText(QString("Внимание: Обрезание канала %1!").arg(clippedNames.join(", ")));
            m_gamutStatusLabel->setStyleSheet("color: #F39C12; font-weight: 600;");

            m_rgbGroupTitle->setText(QString("Модель 1: RGB (sRGB D65 — сработало обрезание %1)").arg(clippedNames.join(", ")));
            m_rClippedInfoLabel->setText(
                QString("Неусеченные расчетные значения: R_raw = %1, G_raw = %2, B_raw = %3")
                    .arg(res.rawR, 0, 'f', 1)
                    .arg(res.rawG, 0, 'f', 1)
                    .arg(res.rawB, 0, 'f', 1)
            );
            m_rClippedInfoLabel->show();

            m_logFrame->setStyleSheet("background-color: #33291E; border: 1px solid #E67E22; border-radius: 6px;");
            m_logTitleLabel->setText("ПРЕДУПРЕЖДЕНИЕ (Gamut Out-of-Bounds / Clamping):");
            m_logTitleLabel->setStyleSheet("color: #F39C12; font-weight: bold; border: none;");
            m_logTextLabel->setText(res.warningMsg);
        } else {
            m_colorSwatchLabel->setText(QString("HEX: %1").arg(hexStr));
            m_previewCard->setStyleSheet("");
            m_previewHeaderLabel->setText("Текущий цвет (Preview)");
            m_previewHeaderLabel->setStyleSheet("color: #B4B8BF; font-weight: 600;");

            m_gamutStatusLabel->setText("Статус: В пределах цветового охвата sRGB");
            m_gamutStatusLabel->setStyleSheet("color: #6AAB73; font-weight: 600;");

            m_rgbGroupTitle->setText("Модель 1: RGB (sRGB D65, 0..255)");
            m_rClippedInfoLabel->hide();

            m_logFrame->setStyleSheet("background-color: #232D26; border: 1px solid #3D6E49; border-radius: 6px;");
            m_logTitleLabel->setText("Журнал вычислений (C++ Core Engine):");
            m_logTitleLabel->setStyleSheet("color: #6AAB73; font-weight: bold; border: none;");
            m_logTextLabel->setText(
                QString("ОК: Пересчет RGB(%1, %2, %3) → XYZ(%4, %5, %6) → LAB(%7, %8, %9) → CMYK(%10%, %11%, %12%, %13%) выполнен без обрезания.")
                    .arg(res.rgb.r).arg(res.rgb.g).arg(res.rgb.b)
                    .arg(res.xyz.x, 0, 'f', 4).arg(res.xyz.y, 0, 'f', 4).arg(res.xyz.z, 0, 'f', 4)
                    .arg(res.lab.L, 0, 'f', 2).arg(res.lab.a, 0, 'f', 2).arg(res.lab.b, 0, 'f', 2)
                    .arg(res.cmyk.c, 0, 'f', 1).arg(res.cmyk.m, 0, 'f', 1).arg(res.cmyk.y, 0, 'f', 1).arg(res.cmyk.k, 0, 'f', 1)
            );
        }

        m_isUpdating = false;
    }

    bool m_isUpdating = false;

    QFrame* m_previewCard = nullptr;
    QLabel* m_previewHeaderLabel = nullptr;
    QLabel* m_colorSwatchLabel = nullptr;
    QLabel* m_gamutStatusLabel = nullptr;

    ColorPaletteWidget* m_paletteWidget = nullptr;

    QLabel* m_rgbGroupTitle = nullptr;
    QLabel* m_rNameLabel = nullptr;
    QLabel* m_rClippedInfoLabel = nullptr;
    QSlider* m_rSlider = nullptr;
    QSlider* m_gSlider = nullptr;
    QSlider* m_bSlider = nullptr;
    QSpinBox* m_rSpin = nullptr;
    QSpinBox* m_gSpin = nullptr;
    QSpinBox* m_bSpin = nullptr;

    QSlider* m_lSlider = nullptr;
    QSlider* m_aSlider = nullptr;
    QSlider* m_bLabSlider = nullptr;
    QDoubleSpinBox* m_lSpin = nullptr;
    QDoubleSpinBox* m_aSpin = nullptr;
    QDoubleSpinBox* m_bLabSpin = nullptr;

    QSlider* m_cSlider = nullptr;
    QSlider* m_mSlider = nullptr;
    QSlider* m_ySlider = nullptr;
    QSlider* m_kSlider = nullptr;
    QDoubleSpinBox* m_cSpin = nullptr;
    QDoubleSpinBox* m_mSpin = nullptr;
    QDoubleSpinBox* m_ySpin = nullptr;
    QDoubleSpinBox* m_kSpin = nullptr;

    QFrame* m_logFrame = nullptr;
    QLabel* m_logTitleLabel = nullptr;
    QLabel* m_logTextLabel = nullptr;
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