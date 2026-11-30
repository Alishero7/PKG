#include <QApplication>
#include <QMainWindow>
#include <QWidget>
#include <QPushButton>
#include <QRadioButton>
#include <QButtonGroup>
#include <QComboBox>
#include <QSpinBox>
#include <QDoubleSpinBox>
#include <QLabel>
#include <QFrame>
#include <QFileDialog>
#include <QImage>
#include <QPixmap>
#include <QPainter>
#include <QColor>
#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QGridLayout>
#include <QStyleFactory>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <vector>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// ============================================================================
// 1. ВЫЧИСЛИТЕЛЬНОЕ ЯДРО ОБРАБОТКИ ИЗОБРАЖЕНИЙ (C++17, без готовых фильтров)
// ============================================================================

enum class ProcessMode {
    EqualizeGrayCdf,
    LinearContrast,
    QuantileContrast,
    EqualizeRgbChannels,
    EqualizeYCbCrLuma,
    LowPassFilter
};

enum class FilterType {
    BoxFilter,
    GaussianFilter
};

struct ProcessingMetrics {
    int width = 0;
    int height = 0;
    int minBefore = 0;
    int maxBefore = 255;
    int minAfter = 0;
    int maxAfter = 255;
    double rmsBefore = 0.0;
    double rmsAfter = 0.0;
    double entropyBefore = 0.0;
    double entropyAfter = 0.0;
    double psnrDb = 0.0;
    double elapsedMs = 0.0;
    QString summaryText;
};

struct ProcessOutput {
    QImage image;
    std::array<uint32_t, 256> histBefore{};
    std::array<uint32_t, 256> histAfter{};
    std::vector<double> kernel;
    int kernelSize = 3;
    ProcessingMetrics metrics;
};

class ImageProcessor {
public:
    static std::array<uint32_t, 256> computeGrayHistogram(const std::vector<uint8_t>& gray) {
        std::array<uint32_t, 256> hist{};
        for (uint8_t v : gray) {
            hist[v]++;
        }
        return hist;
    }

    static std::array<uint32_t, 256> computeImageHistogram(const QImage& img) {
        std::array<uint32_t, 256> hist{};
        if (img.isNull()) return hist;
        QImage rgb = img.convertToFormat(QImage::Format_RGB888);
        int w = rgb.width();
        int h = rgb.height();
        for (int y = 0; y < h; ++y) {
            const uint8_t* line = rgb.constScanLine(y);
            for (int x = 0; x < w; ++x) {
                int r = line[x * 3 + 0];
                int g = line[x * 3 + 1];
                int b = line[x * 3 + 2];
                int lum = static_cast<int>(std::clamp(std::round(0.299 * r + 0.587 * g + 0.114 * b), 0.0, 255.0));
                hist[static_cast<size_t>(lum)]++;
            }
        }
        return hist;
    }

    static double computeRmsContrast(const std::vector<uint8_t>& gray) {
        if (gray.empty()) return 0.0;
        double sum = 0.0;
        for (uint8_t v : gray) sum += static_cast<double>(v);
        double mean = sum / static_cast<double>(gray.size());

        double sqDiff = 0.0;
        for (uint8_t v : gray) {
            double d = static_cast<double>(v) - mean;
            sqDiff += d * d;
        }
        return std::sqrt(sqDiff / static_cast<double>(gray.size()));
    }

    static double computeEntropy(const std::array<uint32_t, 256>& hist, size_t totalPixels) {
        if (totalPixels == 0) return 0.0;
        double entropy = 0.0;
        double total = static_cast<double>(totalPixels);
        for (uint32_t cnt : hist) {
            if (cnt > 0) {
                double p = static_cast<double>(cnt) / total;
                entropy -= p * std::log2(p);
            }
        }
        return entropy;
    }

    static double computePsnr(const std::vector<uint8_t>& refGray, const std::vector<uint8_t>& testGray) {
        if (refGray.empty() || refGray.size() != testGray.size()) return 0.0;
        double mse = 0.0;
        for (size_t i = 0; i < refGray.size(); ++i) {
            double diff = static_cast<double>(refGray[i]) - static_cast<double>(testGray[i]);
            mse += diff * diff;
        }
        mse /= static_cast<double>(refGray.size());
        if (mse <= 1e-12) return 99.9;
        return 10.0 * std::log10((255.0 * 255.0) / mse);
    }

    static std::array<uint8_t, 256> buildEqualizationLut(const std::array<uint32_t, 256>& hist, size_t totalPixels) {
        std::array<uint32_t, 256> cdf{};
        cdf[0] = hist[0];
        uint32_t cdfMin = (cdf[0] > 0) ? cdf[0] : 0;

        for (int i = 1; i < 256; ++i) {
            cdf[i] = cdf[i - 1] + hist[i];
            if (cdfMin == 0 && cdf[i] > 0) {
                cdfMin = cdf[i];
            }
        }

        std::array<uint8_t, 256> lut{};
        double denom = static_cast<double>(totalPixels) - static_cast<double>(cdfMin);
        if (denom <= 0.0) {
            for (int i = 0; i < 256; ++i) {
                lut[i] = static_cast<uint8_t>(i);
            }
            return lut;
        }

        for (int i = 0; i < 256; ++i) {
            if (cdf[i] <= cdfMin) {
                lut[i] = 0;
            } else {
                double norm = (static_cast<double>(cdf[i]) - static_cast<double>(cdfMin)) / denom;
                lut[i] = static_cast<uint8_t>(std::clamp(std::round(norm * 255.0), 0.0, 255.0));
            }
        }
        return lut;
    }

    static std::array<uint8_t, 256> buildLinearLut(int lowIn, int highIn) {
        std::array<uint8_t, 256> lut{};
        if (highIn <= lowIn) {
            for (int i = 0; i < 256; ++i) lut[i] = static_cast<uint8_t>(i);
            return lut;
        }
        double span = static_cast<double>(highIn - lowIn);
        for (int i = 0; i < 256; ++i) {
            if (i <= lowIn) {
                lut[i] = 0;
            } else if (i >= highIn) {
                lut[i] = 255;
            } else {
                double val = ((static_cast<double>(i - lowIn)) * 255.0) / span;
                lut[i] = static_cast<uint8_t>(std::clamp(std::round(val), 0.0, 255.0));
            }
        }
        return lut;
    }

    static std::vector<double> makeKernel(FilterType type, int kSize, double sigma) {
        std::vector<double> kernel(static_cast<size_t>(kSize * kSize), 0.0);
        int r = kSize / 2;
        double sum = 0.0;

        if (type == FilterType::BoxFilter) {
            double w = 1.0 / static_cast<double>(kSize * kSize);
            std::fill(kernel.begin(), kernel.end(), w);
            return kernel;
        }

        double s2 = 2.0 * sigma * sigma;
        for (int ky = -r; ky <= r; ++ky) {
            for (int kx = -r; kx <= r; ++kx) {
                double g = std::exp(-(static_cast<double>(kx * kx + ky * ky)) / s2);
                kernel[static_cast<size_t>((ky + r) * kSize + (kx + r))] = g;
                sum += g;
            }
        }

        if (sum > 0.0) {
            for (double& v : kernel) v /= sum;
        }
        return kernel;
    }

    static std::vector<uint8_t> convolveGray(const std::vector<uint8_t>& src, int w, int h,
                                             const std::vector<double>& kernel, int kSize) {
        std::vector<uint8_t> dst(static_cast<size_t>(w * h), 0);
        int r = kSize / 2;

        auto reflect = [](int idx, int n) -> int {
            if (n <= 1) return 0;
            while (idx < 0 || idx >= n) {
                if (idx < 0) idx = -idx;
                if (idx >= n) idx = 2 * n - idx - 2;
            }
            return idx;
        };

        for (int y = 0; y < h; ++y) {
            for (int x = 0; x < w; ++x) {
                double acc = 0.0;
                for (int ky = -r; ky <= r; ++ky) {
                    int sy = reflect(y + ky, h);
                    for (int kx = -r; kx <= r; ++kx) {
                        int sx = reflect(x + kx, w);
                        double wVal = kernel[static_cast<size_t>((ky + r) * kSize + (kx + r))];
                        acc += static_cast<double>(src[static_cast<size_t>(sy * w + sx)]) * wVal;
                    }
                }
                dst[static_cast<size_t>(y * w + x)] =
                    static_cast<uint8_t>(std::clamp(std::round(acc), 0.0, 255.0));
            }
        }
        return dst;
    }

    static ProcessOutput process(const QImage& inputImg,
                                 ProcessMode mode,
                                 FilterType filterType,
                                 int kernelSize,
                                 double sigma) {
        ProcessOutput out;
        if (inputImg.isNull()) return out;

        QImage srcRgb = inputImg.convertToFormat(QImage::Format_RGB888);
        int w = srcRgb.width();
        int h = srcRgb.height();
        size_t numPixels = static_cast<size_t>(w) * static_cast<size_t>(h);

        std::vector<uint8_t> grayBefore(numPixels, 0);
        for (int y = 0; y < h; ++y) {
            const uint8_t* line = srcRgb.constScanLine(y);
            for (int x = 0; x < w; ++x) {
                int r = line[x * 3 + 0];
                int g = line[x * 3 + 1];
                int b = line[x * 3 + 2];
                int lum = static_cast<int>(std::clamp(std::round(0.299 * r + 0.587 * g + 0.114 * b), 0.0, 255.0));
                grayBefore[static_cast<size_t>(y * w + x)] = static_cast<uint8_t>(lum);
            }
        }

        out.histBefore = computeGrayHistogram(grayBefore);
        int minB = 255, maxB = 0;
        for (uint8_t v : grayBefore) {
            minB = std::min(minB, static_cast<int>(v));
            maxB = std::max(maxB, static_cast<int>(v));
        }
        double rmsB = computeRmsContrast(grayBefore);
        double entB = computeEntropy(out.histBefore, numPixels);

        auto t0 = std::chrono::high_resolution_clock::now();

        QImage dstRgb(w, h, QImage::Format_RGB888);
        std::vector<uint8_t> grayAfter(numPixels, 0);

        if (mode == ProcessMode::EqualizeGrayCdf) {
            std::array<uint8_t, 256> lut = buildEqualizationLut(out.histBefore, numPixels);
            for (size_t i = 0; i < numPixels; ++i) {
                grayAfter[i] = lut[grayBefore[i]];
            }
            for (int y = 0; y < h; ++y) {
                uint8_t* dstLine = dstRgb.scanLine(y);
                for (int x = 0; x < w; ++x) {
                    uint8_t v = grayAfter[static_cast<size_t>(y * w + x)];
                    dstLine[x * 3 + 0] = v;
                    dstLine[x * 3 + 1] = v;
                    dstLine[x * 3 + 2] = v;
                }
            }
            out.image = dstRgb;
        } else if (mode == ProcessMode::LinearContrast) {
            std::array<uint8_t, 256> lut = buildLinearLut(minB, maxB);
            for (int y = 0; y < h; ++y) {
                const uint8_t* sLine = srcRgb.constScanLine(y);
                uint8_t* dLine = dstRgb.scanLine(y);
                for (int x = 0; x < w; ++x) {
                    uint8_t nr = lut[sLine[x * 3 + 0]];
                    uint8_t ng = lut[sLine[x * 3 + 1]];
                    uint8_t nb = lut[sLine[x * 3 + 2]];
                    dLine[x * 3 + 0] = nr;
                    dLine[x * 3 + 1] = ng;
                    dLine[x * 3 + 2] = nb;
                    int lum = static_cast<int>(std::clamp(std::round(0.299 * nr + 0.587 * ng + 0.114 * nb), 0.0, 255.0));
                    grayAfter[static_cast<size_t>(y * w + x)] = static_cast<uint8_t>(lum);
                }
            }
            out.image = dstRgb;
        } else if (mode == ProcessMode::QuantileContrast) {
            uint32_t pLowTarget = static_cast<uint32_t>(std::floor(0.02 * static_cast<double>(numPixels)));
            uint32_t pHighTarget = static_cast<uint32_t>(std::floor(0.98 * static_cast<double>(numPixels)));
            int qLow = minB, qHigh = maxB;
            uint32_t acc = 0;
            bool foundLow = false;
            for (int i = 0; i < 256; ++i) {
                acc += out.histBefore[static_cast<size_t>(i)];
                if (!foundLow && acc >= pLowTarget) {
                    qLow = i;
                    foundLow = true;
                }
                if (acc >= pHighTarget) {
                    qHigh = i;
                    break;
                }
            }
            std::array<uint8_t, 256> lut = buildLinearLut(qLow, qHigh);
            for (int y = 0; y < h; ++y) {
                const uint8_t* sLine = srcRgb.constScanLine(y);
                uint8_t* dLine = dstRgb.scanLine(y);
                for (int x = 0; x < w; ++x) {
                    uint8_t nr = lut[sLine[x * 3 + 0]];
                    uint8_t ng = lut[sLine[x * 3 + 1]];
                    uint8_t nb = lut[sLine[x * 3 + 2]];
                    dLine[x * 3 + 0] = nr;
                    dLine[x * 3 + 1] = ng;
                    dLine[x * 3 + 2] = nb;
                    int lum = static_cast<int>(std::clamp(std::round(0.299 * nr + 0.587 * ng + 0.114 * nb), 0.0, 255.0));
                    grayAfter[static_cast<size_t>(y * w + x)] = static_cast<uint8_t>(lum);
                }
            }
            out.image = dstRgb;
        } else if (mode == ProcessMode::EqualizeRgbChannels) {
            std::array<uint32_t, 256> hR{}, hG{}, hB{};
            for (int y = 0; y < h; ++y) {
                const uint8_t* sLine = srcRgb.constScanLine(y);
                for (int x = 0; x < w; ++x) {
                    hR[sLine[x * 3 + 0]]++;
                    hG[sLine[x * 3 + 1]]++;
                    hB[sLine[x * 3 + 2]]++;
                }
            }
            auto lutR = buildEqualizationLut(hR, numPixels);
            auto lutG = buildEqualizationLut(hG, numPixels);
            auto lutB = buildEqualizationLut(hB, numPixels);

            for (int y = 0; y < h; ++y) {
                const uint8_t* sLine = srcRgb.constScanLine(y);
                uint8_t* dLine = dstRgb.scanLine(y);
                for (int x = 0; x < w; ++x) {
                    uint8_t nr = lutR[sLine[x * 3 + 0]];
                    uint8_t ng = lutG[sLine[x * 3 + 1]];
                    uint8_t nb = lutB[sLine[x * 3 + 2]];
                    dLine[x * 3 + 0] = nr;
                    dLine[x * 3 + 1] = ng;
                    dLine[x * 3 + 2] = nb;
                    int lum = static_cast<int>(std::clamp(std::round(0.299 * nr + 0.587 * ng + 0.114 * nb), 0.0, 255.0));
                    grayAfter[static_cast<size_t>(y * w + x)] = static_cast<uint8_t>(lum);
                }
            }
            out.image = dstRgb;
        } else if (mode == ProcessMode::EqualizeYCbCrLuma) {
            std::vector<double> yCh(numPixels, 0.0);
            std::vector<double> cbCh(numPixels, 128.0);
            std::vector<double> crCh(numPixels, 128.0);
            std::array<uint32_t, 256> hY{};

            for (int y = 0; y < h; ++y) {
                const uint8_t* sLine = srcRgb.constScanLine(y);
                for (int x = 0; x < w; ++x) {
                    double r = static_cast<double>(sLine[x * 3 + 0]);
                    double g = static_cast<double>(sLine[x * 3 + 1]);
                    double b = static_cast<double>(sLine[x * 3 + 2]);

                    double yVal = 0.299 * r + 0.587 * g + 0.114 * b;
                    double cbVal = 128.0 - 0.168736 * r - 0.331264 * g + 0.5 * b;
                    double crVal = 128.0 + 0.5 * r - 0.418688 * g - 0.081312 * b;

                    size_t idx = static_cast<size_t>(y * w + x);
                    yCh[idx] = yVal;
                    cbCh[idx] = cbVal;
                    crCh[idx] = crVal;

                    int yBin = static_cast<int>(std::clamp(std::round(yVal), 0.0, 255.0));
                    hY[static_cast<size_t>(yBin)]++;
                }
            }

            auto lutY = buildEqualizationLut(hY, numPixels);

            for (int y = 0; y < h; ++y) {
                uint8_t* dLine = dstRgb.scanLine(y);
                for (int x = 0; x < w; ++x) {
                    size_t idx = static_cast<size_t>(y * w + x);
                    int yBin = static_cast<int>(std::clamp(std::round(yCh[idx]), 0.0, 255.0));
                    double yEq = static_cast<double>(lutY[static_cast<size_t>(yBin)]);
                    double cb = cbCh[idx] - 128.0;
                    double cr = crCh[idx] - 128.0;

                    double rOut = yEq + 1.402 * cr;
                    double gOut = yEq - 0.344136 * cb - 0.714136 * cr;
                    double bOut = yEq + 1.772 * cb;

                    uint8_t nr = static_cast<uint8_t>(std::clamp(std::round(rOut), 0.0, 255.0));
                    uint8_t ng = static_cast<uint8_t>(std::clamp(std::round(gOut), 0.0, 255.0));
                    uint8_t nb = static_cast<uint8_t>(std::clamp(std::round(bOut), 0.0, 255.0));

                    dLine[x * 3 + 0] = nr;
                    dLine[x * 3 + 1] = ng;
                    dLine[x * 3 + 2] = nb;

                    int lum = static_cast<int>(std::clamp(std::round(0.299 * nr + 0.587 * ng + 0.114 * nb), 0.0, 255.0));
                    grayAfter[idx] = static_cast<uint8_t>(lum);
                }
            }
            out.image = dstRgb;
        } else if (mode == ProcessMode::LowPassFilter) {
            out.kernelSize = kernelSize;
            out.kernel = makeKernel(filterType, kernelSize, sigma);

            std::vector<uint8_t> chR(numPixels), chG(numPixels), chB(numPixels);
            for (int y = 0; y < h; ++y) {
                const uint8_t* sLine = srcRgb.constScanLine(y);
                for (int x = 0; x < w; ++x) {
                    size_t idx = static_cast<size_t>(y * w + x);
                    chR[idx] = sLine[x * 3 + 0];
                    chG[idx] = sLine[x * 3 + 1];
                    chB[idx] = sLine[x * 3 + 2];
                }
            }

            std::vector<uint8_t> outR = convolveGray(chR, w, h, out.kernel, kernelSize);
            std::vector<uint8_t> outG = convolveGray(chG, w, h, out.kernel, kernelSize);
            std::vector<uint8_t> outB = convolveGray(chB, w, h, out.kernel, kernelSize);

            for (int y = 0; y < h; ++y) {
                uint8_t* dLine = dstRgb.scanLine(y);
                for (int x = 0; x < w; ++x) {
                    size_t idx = static_cast<size_t>(y * w + x);
                    dLine[x * 3 + 0] = outR[idx];
                    dLine[x * 3 + 1] = outG[idx];
                    dLine[x * 3 + 2] = outB[idx];
                    int lum = static_cast<int>(std::clamp(std::round(0.299 * outR[idx] + 0.587 * outG[idx] + 0.114 * outB[idx]), 0.0, 255.0));
                    grayAfter[idx] = static_cast<uint8_t>(lum);
                }
            }
            out.image = dstRgb;
        }

        auto t1 = std::chrono::high_resolution_clock::now();
        double elapsedMs = std::chrono::duration<double, std::milli>(t1 - t0).count();

        out.histAfter = computeGrayHistogram(grayAfter);
        int minA = 255, maxA = 0;
        for (uint8_t v : grayAfter) {
            minA = std::min(minA, static_cast<int>(v));
            maxA = std::max(maxA, static_cast<int>(v));
        }
        double rmsA = computeRmsContrast(grayAfter);
        double entA = computeEntropy(out.histAfter, numPixels);
        double psnr = computePsnr(grayBefore, grayAfter);

        out.metrics = { w, h, minB, maxB, minA, maxA, rmsB, rmsA, entB, entA, psnr, elapsedMs, "" };
        return out;
    }

    static QImage generateSampleImage(int presetIndex, int size = 320) {
        QImage img(size, size, QImage::Format_RGB888);
        uint32_t seed = 1337u;
        auto nextRand = [&seed]() -> double {
            seed = seed * 1664525u + 1013904223u;
            return static_cast<double>(seed & 0xFFFFFFu) / static_cast<double>(0x1000000u);
        };

        int cx = size / 3;
        int cy = size / 2;
        int radius = size / 6;
        QRect rectObj(size * 5 / 8, size / 3, size / 4, size / 3);

        for (int y = 0; y < size; ++y) {
            uint8_t* line = img.scanLine(y);
            for (int x = 0; x < size; ++x) {
                double dx = static_cast<double>(x - cx);
                double dy = static_cast<double>(y - cy);
                bool inCircle = (dx * dx + dy * dy) <= static_cast<double>(radius * radius);
                bool inRect = rectObj.contains(x, y);

                double wave = 0.5 + 0.5 * std::sin(x * 0.03) * std::cos(y * 0.03);
                double base = 110.0 + 25.0 * wave;
                if (inCircle) base += 22.0;
                if (inRect) base -= 20.0;

                double r = base, g = base, b = base;

                if (presetIndex == 0) {
                    // Малоконтрастное изображение [85..145]
                    double norm = (base - 65.0) / 110.0;
                    double v = 85.0 + std::clamp(norm, 0.0, 1.0) * 60.0;
                    r = g = b = v;
                } else if (presetIndex == 1) {
                    // Недоэкспонированное цветное изображение [5..70]
                    double factor = 0.25;
                    r = std::clamp(base * factor * 1.15, 5.0, 75.0);
                    g = std::clamp(base * factor * 0.95, 5.0, 75.0);
                    b = std::clamp(base * factor * 1.25, 5.0, 75.0);
                } else if (presetIndex == 2) {
                    // Переэкспонированное (засвеченное) изображение [170..252]
                    double v = 170.0 + ((base - 65.0) / 110.0) * 82.0;
                    r = g = b = std::clamp(v, 170.0, 252.0);
                } else {
                    // Зашумленное изображение (гауссов шум sigma ~ 22)
                    double u1 = std::max(1e-7, nextRand());
                    double u2 = nextRand();
                    double z0 = std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * M_PI * u2);
                    double v = std::clamp(base + z0 * 22.0, 0.0, 255.0);
                    r = g = b = v;
                }

                line[x * 3 + 0] = static_cast<uint8_t>(std::clamp(std::round(r), 0.0, 255.0));
                line[x * 3 + 1] = static_cast<uint8_t>(std::clamp(std::round(g), 0.0, 255.0));
                line[x * 3 + 2] = static_cast<uint8_t>(std::clamp(std::round(b), 0.0, 255.0));
            }
        }
        return img;
    }
};

// ============================================================================
// 2. ВИДЖЕТ ГИСТОГРАММЫ (HistogramWidget)
// ============================================================================

class HistogramWidget final : public QWidget {
    Q_OBJECT
public:
    explicit HistogramWidget(const QColor& barColor, QWidget* parent = nullptr)
        : QWidget(parent), m_barColor(barColor) {
        setMinimumHeight(125);
    }

    void setHistogram(const std::array<uint32_t, 256>& hist) {
        m_hist = hist;
        update();
    }

protected:
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.fillRect(rect(), QColor("#1E1F22"));
        p.setPen(QPen(QColor("#3C3F41"), 1));
        p.drawRoundedRect(rect().adjusted(0, 0, -1, -1), 4, 4);

        uint32_t maxVal = 1;
        for (uint32_t v : m_hist) {
            if (v > maxVal) maxVal = v;
        }

        int padLeft = 8, padRight = 8, padTop = 8, padBottom = 18;
        int plotW = std::max(10, width() - padLeft - padRight);
        int plotH = std::max(10, height() - padTop - padBottom);

        // Ось яркости 0..255
        p.setPen(QColor("#5A5E63"));
        p.drawLine(padLeft, padTop + plotH, padLeft + plotW, padTop + plotH);

        QFont f = font();
        f.setPointSize(8);
        p.setFont(f);
        p.setPen(QColor("#9DA3AE"));
        p.drawText(QRect(padLeft, padTop + plotH + 2, 30, 14), Qt::AlignLeft, "0");
        p.drawText(QRect(padLeft + plotW / 2 - 20, padTop + plotH + 2, 40, 14), Qt::AlignCenter, "128");
        p.drawText(QRect(padLeft + plotW - 30, padTop + plotH + 2, 30, 14), Qt::AlignRight, "255");

        // Отрисовка 256 столбцов гистограммы
        p.setPen(Qt::NoPen);
        p.setBrush(m_barColor);
        double barW = static_cast<double>(plotW) / 256.0;
        for (int i = 0; i < 256; ++i) {
            double normH = static_cast<double>(m_hist[static_cast<size_t>(i)]) / static_cast<double>(maxVal);
            int bh = static_cast<int>(std::round(normH * static_cast<double>(plotH)));
            if (bh > 0) {
                int bx = padLeft + static_cast<int>(std::floor(i * barW));
                int bw = std::max(1, static_cast<int>(std::ceil(barW)));
                p.drawRect(bx, padTop + plotH - bh, bw, bh);
            }
        }
    }

private:
    std::array<uint32_t, 256> m_hist{};
    QColor m_barColor;
};

// ============================================================================
// 3. ГЛАВНОЕ ОКНО ПРИЛОЖЕНИЯ (MainWindow)
// ============================================================================

class MainWindow final : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(QWidget* parent = nullptr)
        : QMainWindow(parent) {
        setWindowTitle("DigitalImageProcessor v1.0 [C++17 / Qt 6.5] — Лабораторная работа № 3 (Вариант 2)");
        resize(1280, 780);

        applyDarkTheme();
        setupUi();

        // Загружаем стартовое малоконтрастное тестовое изображение
        m_sourceImage = ImageProcessor::generateSampleImage(0, 320);
        runProcessing();
    }

private slots:
    void onOpenFile() {
        QString file = QFileDialog::getOpenFileName(
            this, "Открыть изображение", QString(),
            "Изображения (*.png *.jpg *.jpeg *.bmp *.tif *.tiff);;Все файлы (*.*)"
        );
        if (file.isEmpty()) return;
        QImage loaded(file);
        if (!loaded.isNull()) {
            m_sourceImage = loaded.convertToFormat(QImage::Format_RGB888);
            m_journalLabel->setText("Загружен файл: " + QDir::toNativeSeparators(file));
            runProcessing();
        }
    }

    void onPresetChanged(int idx) {
        m_sourceImage = ImageProcessor::generateSampleImage(idx, 320);
        runProcessing();
    }

    void runProcessing() {
        if (m_sourceImage.isNull()) return;

        ProcessMode mode = ProcessMode::EqualizeGrayCdf;
        int checkedId = m_modeGroup->checkedId();
        if (checkedId == 1) mode = ProcessMode::LinearContrast;
        else if (checkedId == 2) mode = ProcessMode::QuantileContrast;
        else if (checkedId == 3) mode = ProcessMode::EqualizeRgbChannels;
        else if (checkedId == 4) mode = ProcessMode::EqualizeYCbCrLuma;
        else if (checkedId == 5) mode = ProcessMode::LowPassFilter;

        FilterType fType = (m_filterTypeCombo->currentIndex() == 0)
                             ? FilterType::BoxFilter
                             : FilterType::GaussianFilter;
        int kSize = m_kernelSizeCombo->currentText().split('x').first().toInt();
        if (kSize != 3 && kSize != 5 && kSize != 7) kSize = 3;
        double sigma = m_sigmaSpin->value();

        ProcessOutput out = ImageProcessor::process(m_sourceImage, mode, fType, kSize, sigma);
        m_resultImage = out.image;

        // Обновляем изображения
        m_srcView->setPixmap(QPixmap::fromImage(m_sourceImage).scaled(
            m_srcView->size() - QSize(12, 12), Qt::KeepAspectRatio, Qt::SmoothTransformation
        ));
        m_dstView->setPixmap(QPixmap::fromImage(m_resultImage).scaled(
            m_dstView->size() - QSize(12, 12), Qt::KeepAspectRatio, Qt::SmoothTransformation
        ));

        // Обновляем гистограммы
        m_histBeforeWidget->setHistogram(out.histBefore);
        m_histAfterWidget->setHistogram(out.histAfter);

        // Обновляем метрики
        const ProcessingMetrics& m = out.metrics;
        m_metricsLabel->setText(
            QString("Размер: %1 × %2 px\n"
                    "Мин/Макс до:   %3 / %4\n"
                    "Мин/Макс после: %5 / %6\n"
                    "Контраст RMS:  %7 → %8\n"
                    "Энтропия H:    %9 → %10 бит\n"
                    "PSNR:          %11 дБ\n"
                    "Время C++:     %12 мс")
                .arg(m.width).arg(m.height)
                .arg(m.minBefore).arg(m.maxBefore)
                .arg(m.minAfter).arg(m.maxAfter)
                .arg(m.rmsBefore, 0, 'f', 1).arg(m.rmsAfter, 0, 'f', 1)
                .arg(m.entropyBefore, 0, 'f', 2).arg(m.entropyAfter, 0, 'f', 2)
                .arg(m.psnrDb, 0, 'f', 1)
                .arg(m.elapsedMs, 0, 'f', 2)
        );

        QString methodDesc;
        switch (mode) {
            case ProcessMode::EqualizeGrayCdf:
                methodDesc = "Глобальная эквализация гистограммы (CDF + LUT)";
                m_resultTitle->setText("Результат: Эквализация гистограммы (CDF)");
                break;
            case ProcessMode::LinearContrast:
                methodDesc = "Линейное контрастирование ([f_min..f_max] -> [0..255])";
                m_resultTitle->setText("Результат: Линейное контрастирование");
                break;
            case ProcessMode::QuantileContrast:
                methodDesc = "Квантильное линейное контрастирование (2%..98%)";
                m_resultTitle->setText("Результат: Квантильное контрастирование");
                break;
            case ProcessMode::EqualizeRgbChannels:
                methodDesc = "Поканальная эквализация RGB";
                m_resultTitle->setText("Результат: Эквализация RGB");
                break;
            case ProcessMode::EqualizeYCbCrLuma:
                methodDesc = "Эквализация яркостного канала Y (YCbCr)";
                m_resultTitle->setText("Результат: Эквализация канала яркости Y");
                break;
            case ProcessMode::LowPassFilter:
                methodDesc = (fType == FilterType::BoxFilter)
                                 ? QString("Низкочастотный Box-фильтр %1×%1 (Reflect)").arg(kSize)
                                 : QString("Низкочастотный фильтр Гаусса %1×%1 (σ = %2, Reflect)")
                                       .arg(kSize).arg(sigma, 0, 'f', 2);
                m_resultTitle->setText("Результат: " + methodDesc);
                break;
        }

        m_journalLabel->setText(
            QString("%1 выполнено за %2 мс. Контраст RMS: %3 → %4, Энтропия H: %5 → %6 бит.")
                .arg(methodDesc)
                .arg(m.elapsedMs, 0, 'f', 2)
                .arg(m.rmsBefore, 0, 'f', 1).arg(m.rmsAfter, 0, 'f', 1)
                .arg(m.entropyBefore, 0, 'f', 2).arg(m.entropyAfter, 0, 'f', 2)
        );
    }

protected:
    void resizeEvent(QResizeEvent* event) override {
        QMainWindow::resizeEvent(event);
        if (!m_sourceImage.isNull() && m_srcView && m_dstView) {
            m_srcView->setPixmap(QPixmap::fromImage(m_sourceImage).scaled(
                m_srcView->size() - QSize(12, 12), Qt::KeepAspectRatio, Qt::SmoothTransformation
            ));
            m_dstView->setPixmap(QPixmap::fromImage(m_resultImage).scaled(
                m_dstView->size() - QSize(12, 12), Qt::KeepAspectRatio, Qt::SmoothTransformation
            ));
        }
    }

private:
    void applyDarkTheme() {
        qApp->setStyle(QStyleFactory::create("Fusion"));
        setStyleSheet(R"(