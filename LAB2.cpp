#include <QApplication>
#include <QMainWindow>
#include <QWidget>
#include <QTableView>
#include <QAbstractTableModel>
#include <QHeaderView>
#include <QPushButton>
#include <QLabel>
#include <QFrame>
#include <QSplitter>
#include <QTextEdit>
#include <QFileDialog>
#include <QMessageBox>
#include <QColor>
#include <QVector>
#include <QString>
#include <QStringList>
#include <QVariant>
#include <QModelIndex>
#include <QPainter>
#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QGridLayout>
#include <QStyleFactory>
#include <QFile>
#include <QTextStream>
#include <QElapsedTimer>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <future>
#include <memory>
#include <string>
#include <vector>

namespace fs = std::filesystem;

// ============================================================================
// 1. СТРУКТУРЫ ДАННЫХ И НИЗКОУРОВНЕВЫЙ БИНАРНЫЙ ПАРСЕР (6 ФОРМАТОВ)
// ============================================================================

struct ImageInfo {
    QString filePath;
    QString fileName;
    QString format = "UNKNOWN";
    uint32_t width = 0;
    uint32_t height = 0;
    int dpiX = 96;
    int dpiY = 96;
    int colorDepth = 0; // BPP
    QString compression;
    uintmax_t fileSizeBytes = 0;
    uintmax_t rawSizeBytes = 0;
    double compressionRatio = 0.0;

    // Бонус-данные для JPEG (DQT 8x8)
    bool hasDqt = false;
    std::array<uint16_t, 64> dqtTable{};
    QString chromaSubsampling = "N/A";
    QString colorSpaceHint = "sRGB / YCbCr";

    // Бонус-данные для GIF (Global Color Table)
    bool hasGifPalette = false;
    QVector<QColor> gifPalette;
    bool gifGctFlag = false;
    uint8_t gifColorResBits = 0;
    bool gifSortFlag = false;
    uint16_t gifGctSize = 0;
    uint8_t gifAspectRatio = 0;

    // Построчный побайтовый/структурный разбор заголовка
    QString headerDump;
    bool valid = false;
    QString errorMsg;
};

class BinaryReader {
public:
    static uint16_t readU16LE(const uint8_t* p) {
        return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
    }

    static uint16_t readU16BE(const uint8_t* p) {
        return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
    }

    static uint32_t readU32LE(const uint8_t* p) {
        return static_cast<uint32_t>(p[0]) |
               (static_cast<uint32_t>(p[1]) << 8) |
               (static_cast<uint32_t>(p[2]) << 16) |
               (static_cast<uint32_t>(p[3]) << 24);
    }

    static uint32_t readU32BE(const uint8_t* p) {
        return (static_cast<uint32_t>(p[0]) << 24) |
               (static_cast<uint32_t>(p[1]) << 16) |
               (static_cast<uint32_t>(p[2]) << 8) |
               static_cast<uint32_t>(p[3]);
    }

    static uint16_t readU16(const uint8_t* p, bool bigEndian) {
        return bigEndian ? readU16BE(p) : readU16LE(p);
    }

    static uint32_t readU32(const uint8_t* p, bool bigEndian) {
        return bigEndian ? readU32BE(p) : readU32LE(p);
    }
};

class IFormatParser {
public:
    virtual ~IFormatParser() = default;
    virtual ImageInfo parse(std::ifstream& file, const fs::path& path, uintmax_t fileSize) const = 0;
};

class PngParser final : public IFormatParser {
public:
    ImageInfo parse(std::ifstream& file, const fs::path& path, uintmax_t fileSize) const override {
        ImageInfo info;
        info.filePath = QString::fromStdWString(path.wstring());
        info.fileName = QString::fromStdString(path.filename().string());
        info.fileSizeBytes = fileSize;
        info.format = "PNG";
        info.compression = "Deflate / LZ77";
        info.dpiX = info.dpiY = 96;

        uint8_t sigAndIhdr[33];
        file.seekg(0, std::ios::beg);
        if (!file.read(reinterpret_cast<char*>(sigAndIhdr), 33)) {
            info.errorMsg = "Не удалось прочитать заголовок PNG.";
            return info;
        }

        const uint8_t pngSig[8] = { 0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A };
        if (std::memcmp(sigAndIhdr, pngSig, 8) != 0 || std::memcmp(sigAndIhdr + 12, "IHDR", 4) != 0) {
            info.errorMsg = "Некорректная сигнатура PNG или отсутствует IHDR.";
            return info;
        }

        uint32_t ihdrLen = BinaryReader::readU32BE(sigAndIhdr + 8);
        info.width = BinaryReader::readU32BE(sigAndIhdr + 16);
        info.height = BinaryReader::readU32BE(sigAndIhdr + 20);
        uint8_t bitDepth = sigAndIhdr[24];
        uint8_t colorType = sigAndIhdr[25];
        uint8_t compMethod = sigAndIhdr[26];
        uint8_t filterMethod = sigAndIhdr[27];
        uint8_t interlace = sigAndIhdr[28];

        int channels = 1;
        QString colorTypeName = "Grayscale";
        switch (colorType) {
            case 0: channels = 1; colorTypeName = "Grayscale"; break;
            case 2: channels = 3; colorTypeName = "RGB"; break;
            case 3: channels = 1; colorTypeName = "Indexed (Palette)"; break;
            case 4: channels = 2; colorTypeName = "Gray + Alpha"; break;
            case 6: channels = 4; colorTypeName = "RGBA"; break;
            default: channels = 1; colorTypeName = "Unknown"; break;
        }
        info.colorDepth = static_cast<int>(bitDepth) * channels;

        // Поиск чанка pHYs для точного расчета DPI
        bool hasPhys = false;
        uint32_t ppmX = 0, ppmY = 0;
        uint8_t physUnit = 0;

        file.seekg(33, std::ios::beg);
        while (file) {
            uint8_t chunkHdr[8];
            if (!file.read(reinterpret_cast<char*>(chunkHdr), 8)) break;
            uint32_t len = BinaryReader::readU32BE(chunkHdr);
            char type[5] = { chunkHdr[4], chunkHdr[5], chunkHdr[6], chunkHdr[7], 0 };

            if (std::strcmp(type, "pHYs") == 0 && len == 9) {
                uint8_t physData[9];
                if (file.read(reinterpret_cast<char*>(physData), 9)) {
                    ppmX = BinaryReader::readU32BE(physData);
                    ppmY = BinaryReader::readU32BE(physData + 4);
                    physUnit = physData[8];
                    if (physUnit == 1 && ppmX > 0 && ppmY > 0) {
                        info.dpiX = static_cast<int>(std::round(ppmX * 0.0254));
                        info.dpiY = static_cast<int>(std::round(ppmY * 0.0254));
                        hasPhys = true;
                    }
                }
                break;
            } else if (std::strcmp(type, "IDAT") == 0 || std::strcmp(type, "IEND") == 0) {
                break;
            } else {
                file.seekg(static_cast<std::streamoff>(len) + 4, std::ios::cur);
            }
        }

        info.headerDump = QString(
            "Сигнатура PNG (8B): 89 50 4E 47 0D 0A 1A 0A\n"
            "Чанк IHDR (len=%1B): %2 x %3 px\n"
            "BitDepth=%4, ColorType=%5 (%6), BPP=%7\n"
            "Compression=%8, Filter=%9, Interlace=%10\n"
            "Чанк pHYs: %11"
        ).arg(ihdrLen)
         .arg(info.width).arg(info.height)
         .arg(bitDepth).arg(colorType).arg(colorTypeName).arg(info.colorDepth)
         .arg(compMethod).arg(filterMethod).arg(interlace)
         .arg(hasPhys
                  ? QString("unit=%1 (м), X=%2 px/m -> %3 DPI, Y=%4 px/m -> %5 DPI")
                        .arg(physUnit).arg(ppmX).arg(info.dpiX).arg(ppmY).arg(info.dpiY)
                  : "отсутствует (принято 96 DPI)");

        info.valid = true;
        return info;
    }
};

class BmpParser final : public IFormatParser {
public:
    ImageInfo parse(std::ifstream& file, const fs::path& path, uintmax_t fileSize) const override {
        ImageInfo info;
        info.filePath = QString::fromStdWString(path.wstring());
        info.fileName = QString::fromStdString(path.filename().string());
        info.fileSizeBytes = fileSize;
        info.format = "BMP";
        info.dpiX = info.dpiY = 96;

        uint8_t hdr[54];
        file.seekg(0, std::ios::beg);
        if (!file.read(reinterpret_cast<char*>(hdr), 54)) {
            info.errorMsg = "Не удалось прочитать заголовки BMP.";
            return info;
        }
        if (hdr[0] != 'B' || hdr[1] != 'M') {
            info.errorMsg = "Некорректная сигнатура BMP.";
            return info;
        }

        uint32_t dataOffset = BinaryReader::readU32LE(hdr + 10);
        uint32_t dibSize = BinaryReader::readU32LE(hdr + 14);
        int32_t w = static_cast<int32_t>(BinaryReader::readU32LE(hdr + 18));
        int32_t h = static_cast<int32_t>(BinaryReader::readU32LE(hdr + 22));
        uint16_t planes = BinaryReader::readU16LE(hdr + 26);
        uint16_t bpp = BinaryReader::readU16LE(hdr + 28);
        uint32_t comp = BinaryReader::readU32LE(hdr + 30);
        int32_t ppmX = static_cast<int32_t>(BinaryReader::readU32LE(hdr + 38));
        int32_t ppmY = static_cast<int32_t>(BinaryReader::readU32LE(hdr + 42));

        info.width = static_cast<uint32_t>(std::abs(w));
        info.height = static_cast<uint32_t>(std::abs(h));
        info.colorDepth = bpp;

        if (ppmX > 0) info.dpiX = static_cast<int>(std::round(ppmX * 0.0254));
        if (ppmY > 0) info.dpiY = static_cast<int>(std::round(ppmY * 0.0254));

        switch (comp) {
            case 0: info.compression = "BI_RGB (Без сжатия)"; break;
            case 1: info.compression = "BI_RLE8 (RLE)"; break;
            case 2: info.compression = "BI_RLE4 (RLE)"; break;
            case 3: info.compression = "BI_BITFIELDS (Без сжатия)"; break;
            default: info.compression = QString("BMP Comp (%1)").arg(comp); break;
        }

        info.headerDump = QString(
            "Сигнатура: 'BM' | DataOffset=%1 B | DIB Header=%2 B\n"
            "Размеры: %3 x %4 px (top-down=%5)\n"
            "Planes=%6 | BPP=%7 bit | Compression=%8\n"
            "Разрешение: %9 x %10 px/m -> %11 x %12 DPI"
        ).arg(dataOffset).arg(dibSize)
         .arg(info.width).arg(info.height).arg(h < 0 ? "Да" : "Нет")
         .arg(planes).arg(info.colorDepth).arg(info.compression)
         .arg(ppmX).arg(ppmY).arg(info.dpiX).arg(info.dpiY);

        info.valid = true;
        return info;
    }
};

class GifParser final : public IFormatParser {
public:
    ImageInfo parse(std::ifstream& file, const fs::path& path, uintmax_t fileSize) const override {
        ImageInfo info;
        info.filePath = QString::fromStdWString(path.wstring());
        info.fileName = QString::fromStdString(path.filename().string());
        info.fileSizeBytes = fileSize;
        info.format = "GIF";
        info.compression = "LZW";
        info.dpiX = info.dpiY = 72;

        uint8_t hdr[13];
        file.seekg(0, std::ios::beg);
        if (!file.read(reinterpret_cast<char*>(hdr), 13)) {
            info.errorMsg = "Не удалось прочитать заголовок GIF.";
            return info;
        }

        char ver[7] = { 0 };
        std::memcpy(ver, hdr, 6);
        if (std::strcmp(ver, "GIF87a") != 0 && std::strcmp(ver, "GIF89a") != 0) {
            info.errorMsg = "Некорректная сигнатура GIF.";
            return info;
        }

        info.width = BinaryReader::readU16LE(hdr + 6);
        info.height = BinaryReader::readU16LE(hdr + 8);
        uint8_t packed = hdr[10];
        info.gifAspectRatio = hdr[12];

        info.gifGctFlag = (packed & 0x80) != 0;
        info.gifColorResBits = static_cast<uint8_t>(((packed >> 4) & 0x07) + 1);
        info.gifSortFlag = (packed & 0x08) != 0;
        uint8_t gctPow = static_cast<uint8_t>((packed & 0x07) + 1);
        info.gifGctSize = static_cast<uint16_t>(1u << gctPow);
        info.colorDepth = gctPow;

        if (info.gifGctFlag) {
            std::vector<uint8_t> palBytes(static_cast<size_t>(info.gifGctSize) * 3);
            if (file.read(reinterpret_cast<char*>(palBytes.data()), static_cast<std::streamsize>(palBytes.size()))) {
                info.hasGifPalette = true;
                info.gifPalette.reserve(info.gifGctSize);
                for (uint16_t i = 0; i < info.gifGctSize; ++i) {
                    size_t idx = static_cast<size_t>(i) * 3;
                    info.gifPalette.append(QColor(palBytes[idx], palBytes[idx + 1], palBytes[idx + 2]));
                }
            }
        }

        info.headerDump = QString(
            "Сигнатура: '%1'\n"
            "Logical Screen Width (0x06): %2 px\n"
            "Logical Screen Height (0x08): %3 px\n"
            "Packed Fields (0x0A): 0x%4\n"
            "  ├─ Global Color Table Flag: %5\n"
            "  ├─ Color Resolution: %6 bit/канал\n"
            "  ├─ Sort Flag: %7\n"
            "  └─ Size of Global Palette: 2^%8 = %9 цветов (%10 B)\n"
            "Pixel Aspect Ratio (0x0C): 0x%11 | Сжатие: LZW"
        ).arg(ver)
         .arg(info.width).arg(info.height)
         .arg(packed, 2, 16, QChar('0')).toUpper()
         .arg(info.gifGctFlag ? 1 : 0)
         .arg(info.gifColorResBits)
         .arg(info.gifSortFlag ? 1 : 0)
         .arg(gctPow).arg(info.gifGctSize).arg(info.gifGctSize * 3)
         .arg(info.gifAspectRatio, 2, 16, QChar('0')).toUpper();

        info.valid = true;
        return info;
    }
};

class PcxParser final : public IFormatParser {
public:
    ImageInfo parse(std::ifstream& file, const fs::path& path, uintmax_t fileSize) const override {
        ImageInfo info;
        info.filePath = QString::fromStdWString(path.wstring());
        info.fileName = QString::fromStdString(path.filename().string());
        info.fileSizeBytes = fileSize;
        info.format = "PCX";
        info.compression = "RLE (Run-Length Encoding)";

        uint8_t hdr[128];
        file.seekg(0, std::ios::beg);
        if (!file.read(reinterpret_cast<char*>(hdr), 128)) {
            info.errorMsg = "Не удалось прочитать 128-байтный заголовок PCX.";
            return info;
        }
        if (hdr[0] != 0x0A) {
            info.errorMsg = "Некорректная сигнатура PCX (ожидался 0x0A).";
            return info;
        }

        uint8_t ver = hdr[1];
        uint8_t enc = hdr[2];
        uint8_t bitsPerPlane = hdr[3];
        uint16_t xMin = BinaryReader::readU16LE(hdr + 4);
        uint16_t yMin = BinaryReader::readU16LE(hdr + 6);
        uint16_t xMax = BinaryReader::readU16LE(hdr + 8);
        uint16_t yMax = BinaryReader::readU16LE(hdr + 10);
        uint16_t hRes = BinaryReader::readU16LE(hdr + 12);
        uint16_t vRes = BinaryReader::readU16LE(hdr + 14);
        uint8_t colorPlanes = hdr[65];

        info.width = (xMax >= xMin) ? static_cast<uint32_t>(xMax - xMin + 1) : 0;
        info.height = (yMax >= yMin) ? static_cast<uint32_t>(yMax - yMin + 1) : 0;
        info.colorDepth = static_cast<int>(bitsPerPlane) * static_cast<int>(colorPlanes);
        info.dpiX = (hRes > 0) ? static_cast<int>(hRes) : 72;
        info.dpiY = (vRes > 0) ? static_cast<int>(vRes) : 72;

        if (enc != 1) {
            info.compression = QString("PCX Enc (%1)").arg(enc);
        }

        info.headerDump = QString(
            "Сигнатура: 0x0A | Version: %1 | Encoding: %2 (RLE)\n"
            "Окно: X[%1..%2], Y[%3..%4] -> %5 x %6 px\n"
            "BitsPerPlane=%7, ColorPlanes=%8 -> BPP=%9 bit\n"
            "HRes/VRes: %10 x %11 DPI"
        ).arg(ver).arg(enc)
         .arg(xMin).arg(xMax).arg(yMin).arg(yMax)
         .arg(info.width).arg(info.height)
         .arg(bitsPerPlane).arg(colorPlanes).arg(info.colorDepth)
         .arg(info.dpiX).arg(info.dpiY);

        info.valid = true;
        return info;
    }
};

class JpegParser final : public IFormatParser {
public:
    ImageInfo parse(std::ifstream& file, const fs::path& path, uintmax_t fileSize) const override {
        ImageInfo info;
        info.filePath = QString::fromStdWString(path.wstring());
        info.fileName = QString::fromStdString(path.filename().string());
        info.fileSizeBytes = fileSize;
        info.format = "JPEG";
        info.compression = "DCT";
        info.dpiX = info.dpiY = 96;

        uint8_t soi[2];
        file.seekg(0, std::ios::beg);
        if (!file.read(reinterpret_cast<char*>(soi), 2) || soi[0] != 0xFF || soi[1] != 0xD8) {
            info.errorMsg = "Некорректная сигнатура SOI JPEG (FF D8).";
            return info;
        }

        bool hasJfifDpi = false;
        bool hasSof = false;
        int precision = 8;
        int components = 3;

        while (file) {
            uint8_t mHdr[2];
            if (!file.read(reinterpret_cast<char*>(mHdr), 2)) break;

            if (mHdr[0] != 0xFF) {
                continue;
            }
            uint8_t marker = mHdr[1];
            while (marker == 0xFF && file) {
                char nextByte = 0;
                if (!file.read(&nextByte, 1)) break;
                marker = static_cast<uint8_t>(nextByte);
            }

            // Маркеры без длины сегмента (SOS, EOI, RSTn)
            if (marker == 0xD9 || marker == 0xDA || (marker >= 0xD0 && marker <= 0xD7)) {
                if (marker == 0xDA || marker == 0xD9) break;
                continue;
            }

            uint8_t lenBytes[2];
            if (!file.read(reinterpret_cast<char*>(lenBytes), 2)) break;
            uint16_t segLen = BinaryReader::readU16BE(lenBytes);
            if (segLen < 2) break;

            size_t payloadLen = static_cast<size_t>(segLen) - 2;
            std::vector<uint8_t> payload(payloadLen);
            if (payloadLen > 0 && !file.read(reinterpret_cast<char*>(payload.data()), static_cast<std::streamsize>(payloadLen))) {
                break;
            }

            // APP0 (JFIF)
            if (marker == 0xE0 && payloadLen >= 12 && std::memcmp(payload.data(), "JFIF\0", 5) == 0) {
                uint8_t units = payload[7];
                uint16_t xDen = BinaryReader::readU16BE(payload.data() + 8);
                uint16_t yDen = BinaryReader::readU16BE(payload.data() + 10);
                if (xDen > 0 && yDen > 0) {
                    if (units == 1) {
                        info.dpiX = static_cast<int>(xDen);
                        info.dpiY = static_cast<int>(yDen);
                        hasJfifDpi = true;
                    } else if (units == 2) {
                        info.dpiX = static_cast<int>(std::round(xDen * 2.54));
                        info.dpiY = static_cast<int>(std::round(yDen * 2.54));
                        hasJfifDpi = true;
                    }
                }
            }

            // DQT (Quantization Table)
            if (marker == 0xDB && payloadLen > 0) {
                size_t pos = 0;
                while (pos < payloadLen) {
                    uint8_t pqTq = payload[pos++];
                    uint8_t pq = (pqTq >> 4) & 0x0F; // 0 -> 8-bit, 1 -> 16-bit
                    uint8_t tq = pqTq & 0x0F;        // 0 -> обычно яркость (Y)
                    size_t elemBytes = (pq == 0) ? 1 : 2;
                    if (pos + 64 * elemBytes > payloadLen) break;

                    if (tq == 0 || !info.hasDqt) {
                        for (int i = 0; i < 64; ++i) {
                            if (pq == 0) {
                                info.dqtTable[i] = payload[pos + i];
                            } else {
                                info.dqtTable[i] = BinaryReader::readU16BE(payload.data() + pos + i * 2);
                            }
                        }
                        info.hasDqt = true;
                    }
                    pos += 64 * elemBytes;
                }
            }

            // SOF0 (Baseline DCT) или SOF2 (Progressive DCT)
            if ((marker == 0xC0 || marker == 0xC2) && payloadLen >= 6) {
                precision = payload[0];
                info.height = BinaryReader::readU16BE(payload.data() + 1);
                info.width = BinaryReader::readU16BE(payload.data() + 3);
                components = payload[5];
                info.colorDepth = precision * components;
                info.compression = (marker == 0xC0) ? "DCT Baseline" : "DCT Progressive";
                hasSof = true;

                if (components == 1) {
                    info.chromaSubsampling = "4:0:0 (Gray)";
                    info.colorSpaceHint = "Grayscale";
                } else if (components == 3 && payloadLen >= 12) {
                    uint8_t h0 = (payload[7] >> 4) & 0x0F;
                    uint8_t v0 = payload[7] & 0x0F;
                    uint8_t h1 = (payload[10] >> 4) & 0x0F;
                    uint8_t v1 = payload[10] & 0x0F;
                    if (h0 == 2 && v0 == 2 && h1 == 1 && v1 == 1) {
                        info.chromaSubsampling = "4:2:0";
                    } else if (h0 == 2 && v0 == 1 && h1 == 1 && v1 == 1) {
                        info.chromaSubsampling = "4:2:2";
                    } else {
                        info.chromaSubsampling = "4:4:4";
                    }
                    info.colorSpaceHint = "YCbCr / sRGB";
                    info.compression += QString(" (%1)").arg(info.chromaSubsampling);
                } else if (components == 4) {
                    info.chromaSubsampling = "4-Comp";
                    info.colorSpaceHint = "CMYK / YCCK";
                }
            }

            if (hasSof && info.hasDqt && hasJfifDpi) {
                // Можно продолжить или остановиться после SOF+DQT; для скорости останавливаемся как только есть SOF и DQT
                if (marker == 0xC0 || marker == 0xC2 || marker == 0xDB) {
                    // не прерываем сразу, если SOF идет после DQT
                }
            }
        }

        if (!hasSof) {
            info.errorMsg = "Не найден сегмент кадра SOF0/SOF2 в JPEG.";
            return info;
        }

        info.headerDump = QString(
            "Сигнатура SOI: FF D8 | Формат: %1\n"
            "Размеры (SOF): %2 x %3 px | Precision=%4 bit\n"
            "Компонентов: %5 (%6) | BPP=%7 bit\n"
            "Сжатие: %8 | Субдискретизация: %9\n"
            "Разрешение: %10 x %11 DPI (%12)\n"
            "Матрица DQT (Яркость): %13"
        ).arg(info.format)
         .arg(info.width).arg(info.height).arg(precision)
         .arg(components).arg(info.colorSpaceHint).arg(info.colorDepth)
         .arg(info.compression).arg(info.chromaSubsampling)
         .arg(info.dpiX).arg(info.dpiY)
         .arg(hasJfifDpi ? "APP0 JFIF" : "По умолчанию 96 DPI")
         .arg(info.hasDqt ? "Извлечена (64 коэфф.)" : "Не найдена");

        info.valid = true;
        return info;
    }
};

class TiffParser final : public IFormatParser {
public:
    ImageInfo parse(std::ifstream& file, const fs::path& path, uintmax_t fileSize) const override {
        ImageInfo info;
        info.filePath = QString::fromStdWString(path.wstring());
        info.fileName = QString::fromStdString(path.filename().string());
        info.fileSizeBytes = fileSize;
        info.format = "TIFF";
        info.compression = "Uncompressed";
        info.dpiX = info.dpiY = 72;

        uint8_t hdr[8];
        file.seekg(0, std::ios::beg);
        if (!file.read(reinterpret_cast<char*>(hdr), 8)) {
            info.errorMsg = "Не удалось прочитать заголовок TIFF.";
            return info;
        }

        bool bigEndian = false;
        if (hdr[0] == 'I' && hdr[1] == 'I') {
            bigEndian = false;
        } else if (hdr[0] == 'M' && hdr[1] == 'M') {
            bigEndian = true;
        } else {
            info.errorMsg = "Некорректный порядок байтов TIFF (ожидалось II или MM).";
            return info;
        }

        uint16_t magic = BinaryReader::readU16(hdr + 2, bigEndian);
        if (magic != 42) {
            info.errorMsg = "Некорректное магическое число TIFF (не 42).";
            return info;
        }

        uint32_t ifdOffset = BinaryReader::readU32(hdr + 4, bigEndian);
        file.seekg(static_cast<std::streamoff>(ifdOffset), std::ios::beg);

        uint8_t countBytes[2];
        if (!file.read(reinterpret_cast<char*>(countBytes), 2)) {
            info.errorMsg = "Не удалось прочитать счетчик тегов IFD0.";
            return info;
        }
        uint16_t entryCount = BinaryReader::readU16(countBytes, bigEndian);

        uint16_t compCode = 1;
        uint16_t resUnit = 2; // 1 = no unit, 2 = inch, 3 = cm
        double xRes = 72.0;
        double yRes = 72.0;
        std::vector<uint16_t> bpsValues;

        auto readRationalAt = [&](uint32_t offset) -> double {
            std::streampos saved = file.tellg();
            file.seekg(static_cast<std::streamoff>(offset), std::ios::beg);
            uint8_t rat[8];
            double val = 72.0;
            if (file.read(reinterpret_cast<char*>(rat), 8)) {
                uint32_t num = BinaryReader::readU32(rat, bigEndian);
                uint32_t den = BinaryReader::readU32(rat + 4, bigEndian);
                if (den != 0) {
                    val = static_cast<double>(num) / static_cast<double>(den);
                }
            }
            file.seekg(saved);
            return val;
        };

        for (uint16_t i = 0; i < entryCount; ++i) {
            uint8_t entry[12];
            if (!file.read(reinterpret_cast<char*>(entry), 12)) break;

            uint16_t tag = BinaryReader::readU16(entry, bigEndian);
            uint16_t type = BinaryReader::readU16(entry + 2, bigEndian);
            uint32_t count = BinaryReader::readU32(entry + 4, bigEndian);
            uint32_t valOrOff = BinaryReader::readU32(entry + 8, bigEndian);

            auto getShortVal = [&](size_t idx) -> uint16_t {
                if (idx == 0) {
                    return bigEndian ? static_cast<uint16_t>(valOrOff >> 16)
                                     : static_cast<uint16_t>(valOrOff & 0xFFFF);
                }
                return 0;
            };

            switch (tag) {
                case 256: // ImageWidth
                    info.width = (type == 3) ? getShortVal(0) : valOrOff;
                    break;
                case 257: // ImageLength (Height)
                    info.height = (type == 3) ? getShortVal(0) : valOrOff;
                    break;
                case 258: // BitsPerSample
                    if (count == 1 && type == 3) {
                        bpsValues.push_back(getShortVal(0));
                    } else if (count > 1 && type == 3) {
                        std::streampos saved = file.tellg();
                        file.seekg(static_cast<std::streamoff>(valOrOff), std::ios::beg);
                        for (uint32_t k = 0; k < count; ++k) {
                            uint8_t sb[2];
                            if (file.read(reinterpret_cast<char*>(sb), 2)) {
                                bpsValues.push_back(BinaryReader::readU16(sb, bigEndian));
                            }
                        }
                        file.seekg(saved);
                    }
                    break;
                case 259: // Compression
                    compCode = (type == 3) ? getShortVal(0) : static_cast<uint16_t>(valOrOff);
                    break;
                case 282: // XResolution (RATIONAL)
                    xRes = readRationalAt(valOrOff);
                    break;
                case 283: // YResolution (RATIONAL)
                    yRes = readRationalAt(valOrOff);
                    break;
                case 296: // ResolutionUnit
                    resUnit = (type == 3) ? getShortVal(0) : static_cast<uint16_t>(valOrOff);
                    break;
                default:
                    break;
            }
        }

        int totalBps = 0;
        for (uint16_t b : bpsValues) totalBps += static_cast<int>(b);
        info.colorDepth = (totalBps > 0) ? totalBps : 8;

        switch (compCode) {
            case 1: info.compression = "Uncompressed (Без сжатия)"; break;
            case 2: info.compression = "CCITT Group 3 (1D)"; break;
            case 3: info.compression = "CCITT Group 3 Fax"; break;
            case 4: info.compression = "CCITT Group 4 Fax"; break;
            case 5: info.compression = "LZW Compression"; break;
            case 6: info.compression = "JPEG (Old)"; break;
            case 7: info.compression = "JPEG (DCT)"; break;
            case 8: info.compression = "Deflate / ZIP"; break;
            case 32773: info.compression = "PackBits (RLE)"; break;
            default: info.compression = QString("TIFF Comp (%1)").arg(compCode); break;
        }

        double kUnit = (resUnit == 3) ? 2.54 : 1.0;
        info.dpiX = std::max(1, static_cast<int>(std::round(xRes * kUnit)));
        info.dpiY = std::max(1, static_cast<int>(std::round(yRes * kUnit)));

        info.headerDump = QString(
            "Endianness: %1 | IFD0 Offset: %2 | Тегов: %3\n"
            "Размеры: %4 x %5 px | BPP: %6 bit\n"
            "Compression Tag (259): %7 (%8)\n"
            "ResolutionUnit (296): %9 | Разрешение: %10 x %11 DPI"
        ).arg(bigEndian ? "Big-Endian (MM)" : "Little-Endian (II)")
         .arg(ifdOffset).arg(entryCount)
         .arg(info.width).arg(info.height).arg(info.colorDepth)
         .arg(compCode).arg(info.compression)
         .arg(resUnit).arg(info.dpiX).arg(info.dpiY);

        info.valid = true;
        return info;
    }
};

class MetadataExtractor {
public:
    MetadataExtractor() {
        m_png  = std::make_unique<PngParser>();
        m_bmp  = std::make_unique<BmpParser>();
        m_gif  = std::make_unique<GifParser>();
        m_pcx  = std::make_unique<PcxParser>();
        m_jpeg = std::make_unique<JpegParser>();
        m_tiff = std::make_unique<TiffParser>();
    }

    ImageInfo inspectFile(const fs::path& path) const {
        ImageInfo info;
        info.filePath = QString::fromStdWString(path.wstring());
        info.fileName = QString::fromStdString(path.filename().string());

        std::error_code ec;
        info.fileSizeBytes = fs::file_size(path, ec);

        std::ifstream file(path, std::ios::binary);
        if (!file.is_open()) {
            info.errorMsg = "Ошибка открытия файла.";
            return info;
        }

        uint8_t magic[16] = { 0 };
        file.read(reinterpret_cast<char*>(magic), 16);
        std::streamsize got = file.gcount();
        if (got < 4) {
            info.errorMsg = "Файл слишком мал для анализа сигнатуры.";
            return info;
        }

        const uint8_t pngSig[8] = { 0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A };

        if (magic[0] == 0xFF && magic[1] == 0xD8) {
            info = m_jpeg->parse(file, path, info.fileSizeBytes);
        } else if (got >= 8 && std::memcmp(magic, pngSig, 8) == 0) {
            info = m_png->parse(file, path, info.fileSizeBytes);
        } else if (got >= 6 && (std::memcmp(magic, "GIF87a", 6) == 0 || std::memcmp(magic, "GIF89a", 6) == 0)) {
            info = m_gif->parse(file, path, info.fileSizeBytes);
        } else if ((magic[0] == 'I' && magic[1] == 'I' && magic[2] == 0x2A && magic