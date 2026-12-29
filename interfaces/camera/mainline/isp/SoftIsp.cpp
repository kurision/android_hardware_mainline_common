/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "MainlineCamera_Isp"

#include "isp/SoftIsp.h"

#if defined(__aarch64__)
#include <arm_neon.h>
#endif

#include <algorithm>
#include <atomic>
#include <cmath>
#include <thread>

#include <android-base/logging.h>
#include <libyuv/convert.h>

namespace aidl::android::hardware::camera::mainline {

namespace {

// Statistics come from every kStatsStep-th 2x2 block in both directions.
constexpr uint32_t kStatsStep = 4;
// Samples at or above this fraction of the white level count as clipped.
constexpr double kClipped = 0.95;

double SrgbGamma(double linear) {
    return linear <= 0.0031308 ? 12.92 * linear : 1.055 * std::pow(linear, 1.0 / 2.4) - 0.055;
}

int Reflect(int i, int n) {
    return i < 0 ? -i : i >= n ? 2 * n - 2 - i : i;
}

// Output rows converted at a time; keeps the buffers of a strip in the cache.
constexpr int kStripRows = 8;
constexpr unsigned int kMaxThreads = 6;
// Smaller frames are not worth more threads.
constexpr int kMinRowsPerThread = 120;
// Output rows a thread takes at a time, whole strips.
constexpr int kRowsPerTurn = 6 * kStripRows;

#if defined(__aarch64__)
uint8x16_t Average4(uint8x16_t a, uint8x16_t b, uint8x16_t c, uint8x16_t d) {
    const uint16x8_t low = vaddq_u16(vaddl_u8(vget_low_u8(a), vget_low_u8(b)),
                                     vaddl_u8(vget_low_u8(c), vget_low_u8(d)));
    const uint16x8_t high = vaddq_u16(vaddl_high_u8(a, b), vaddl_high_u8(c, d));
    return vrshrn_high_n_u16(vrshrn_n_u16(low, 2), high, 2);
}

// The vector part of DemosaicRow(): 16 pairs of an even and an odd column at a
// time, from column 2 on. Returns the first column left to do.
int DemosaicPairs(const uint8_t* __restrict up, const uint8_t* __restrict mid,
                  const uint8_t* __restrict down, int width, int own, bool green_first,
                  uint8_t* __restrict argb) {
    int x = 2;
    for (; x + 33 <= width; x += 32) {
        // Columns: left of the even ones, even, odd, right of the odd ones.
        const auto load = [x](const uint8_t* row) __attribute__((always_inline)) {
            const uint8x16x2_t center = vld2q_u8(row + x);
            uint8x16x4_t columns;
            columns.val[0] = vld2q_u8(row + x - 1).val[0];
            columns.val[1] = center.val[0];
            columns.val[2] = center.val[1];
            columns.val[3] = vld2q_u8(row + x + 1).val[1];
            return columns;
        };
        const uint8x16x4_t u = load(up);
        const uint8x16x4_t m = load(mid);
        const uint8x16x4_t d = load(down);

        // Green at column c, and red or blue there.
        uint8x16_t rows[3][2];  // this row's colour, green, the other colour
        const int green = green_first ? 1 : 2;
        const int color = green_first ? 2 : 1;
        rows[0][green - 1] = vrhaddq_u8(m.val[green - 1], m.val[green + 1]);
        rows[1][green - 1] = m.val[green];
        rows[2][green - 1] = vrhaddq_u8(u.val[green], d.val[green]);
        rows[0][color - 1] = m.val[color];
        rows[1][color - 1] =
                Average4(m.val[color - 1], m.val[color + 1], u.val[color], d.val[color]);
        rows[2][color - 1] = Average4(u.val[color - 1], u.val[color + 1], d.val[color - 1],
                                      d.val[color + 1]);

        uint8x16x4_t low;
        uint8x16x4_t high;
        low.val[own] = vzip1q_u8(rows[0][0], rows[0][1]);
        high.val[own] = vzip2q_u8(rows[0][0], rows[0][1]);
        low.val[1] = vzip1q_u8(rows[1][0], rows[1][1]);
        high.val[1] = vzip2q_u8(rows[1][0], rows[1][1]);
        low.val[2 - own] = vzip1q_u8(rows[2][0], rows[2][1]);
        high.val[2 - own] = vzip2q_u8(rows[2][0], rows[2][1]);
        low.val[3] = high.val[3] = vdupq_n_u8(255);
        vst4q_u8(argb + 4 * x, low);
        vst4q_u8(argb + 4 * x + 64, high);
    }
    return x;
}
#endif

// Demosaics one row. `red_row`: the row has the red samples, not the blue
// ones. `green_first`: its first sample is green.
void DemosaicRow(const uint8_t* __restrict up, const uint8_t* __restrict mid,
                 const uint8_t* __restrict down, int width, bool red_row, bool green_first,
                 uint8_t* __restrict argb) {
    // Byte offsets of this row's colour and of the other one.
    const int own = red_row ? 2 : 0;
    const int other = red_row ? 0 : 2;
    const auto pixel = [&](int x, int left, int right) __attribute__((always_inline)) {
        uint8_t* out = argb + 4 * x;
        if (((x & 1) == 0) == green_first) {
            out[own] = static_cast<uint8_t>((mid[left] + mid[right] + 1) >> 1);
            out[1] = mid[x];
            out[other] = static_cast<uint8_t>((up[x] + down[x] + 1) >> 1);
        } else {
            out[own] = mid[x];
            out[1] = static_cast<uint8_t>((mid[left] + mid[right] + up[x] + down[x] + 2) >> 2);
            out[other] = static_cast<uint8_t>(
                    (up[left] + up[right] + down[left] + down[right] + 2) >> 2);
        }
        out[3] = 255;
    };
    pixel(0, Reflect(-1, width), Reflect(1, width));
    int x = 1;
#if defined(__aarch64__)
    if (width > 34) {
        pixel(1, 0, 2);
        x = DemosaicPairs(up, mid, down, width, own, green_first, argb);
    }
#endif
    for (; x + 2 < width; x += 2) {
        pixel(x, x - 1, x + 1);
        pixel(x + 1, x, x + 2);
    }
    for (; x < width; ++x) pixel(x, x - 1, Reflect(x + 1, width));
}

// Applies kSaturation to a chroma plane.
void Saturate(uint8_t* __restrict plane, size_t size) {
    static_assert(SoftIsp::kSaturation == 1.25);
    for (size_t i = 0; i < size; ++i) {
        const int16_t scaled = static_cast<int16_t>((5 * (plane[i] - 128) + 2) >> 2);
        plane[i] = static_cast<uint8_t>(
                std::min<int16_t>(std::max<int16_t>(scaled, 16 - 128), 240 - 128) + 128);
    }
}

// Samples of a MIPI packed 10 bit row through the lookup tables of its even
// and its odd columns. `width` is even.
void LookUpPacked10(const uint8_t* __restrict src, int width, const uint8_t* __restrict even,
                    const uint8_t* __restrict odd, uint8_t* __restrict dst) {
    int x = 0;
    for (; x + 4 <= width; x += 4, src += 5) {
        const uint32_t low = src[4];
        dst[x] = even[(src[0] << 2) | (low & 3)];
        dst[x + 1] = odd[(src[1] << 2) | ((low >> 2) & 3)];
        dst[x + 2] = even[(src[2] << 2) | ((low >> 4) & 3)];
        dst[x + 3] = odd[(src[3] << 2) | (low >> 6)];
    }
    if (x < width) {
        dst[x] = even[(src[0] << 2) | (src[4] & 3)];
        dst[x + 1] = odd[(src[1] << 2) | ((src[4] >> 2) & 3)];
    }
}

// One output row from kScale rows of samples, `width` each: averages the
// samples of every colour in blocks of kScale x kScale.
template <int kScale>
void BinRow(const uint16_t* raw, int width, const BayerFormat& bayer,
            const std::array<std::vector<uint8_t>, 4>& luts, uint8_t* __restrict argb) {
    constexpr int kSamples = (kScale / 2) * (kScale / 2);
    // Position of each colour in the 2x2 pattern.
    int offsets[4] = {};
    for (int i = 0; i < 4; ++i) {
        offsets[static_cast<int>(bayer.pattern[i])] = (i >> 1) * width + (i & 1);
    }
    const uint16_t* red = raw + offsets[static_cast<int>(BayerColor::kRed)];
    const uint16_t* green_red = raw + offsets[static_cast<int>(BayerColor::kGreenRed)];
    const uint16_t* green_blue = raw + offsets[static_cast<int>(BayerColor::kGreenBlue)];
    const uint16_t* blue = raw + offsets[static_cast<int>(BayerColor::kBlue)];
    const uint8_t* red_lut = luts[static_cast<int>(BayerColor::kRed)].data();
    const uint8_t* green_lut = luts[static_cast<int>(BayerColor::kGreenRed)].data();
    const uint8_t* blue_lut = luts[static_cast<int>(BayerColor::kBlue)].data();
    for (int x = 0; x + kScale <= width; x += kScale, argb += 4) {
        uint32_t r = 0, g = 0, b = 0;
        for (int dy = 0; dy < kScale; dy += 2) {
            for (int dx = 0; dx < kScale; dx += 2) {
                const int i = dy * width + x + dx;
                r += red[i];
                g += green_red[i] + green_blue[i];
                b += blue[i];
            }
        }
        argb[0] = blue_lut[b / kSamples];
        argb[1] = green_lut[g / (2 * kSamples)];
        argb[2] = red_lut[r / kSamples];
        argb[3] = 255;
    }
}

// BinRow<4> straight from MIPI packed 10 bit rows, `stride` bytes apart: the
// sum of the high 8 bits of four samples is their 10 bit average, almost.
void BinPackedRow4(const uint8_t* __restrict src, size_t stride, int width,
                   const BayerFormat& bayer, const std::array<std::vector<uint8_t>, 4>& luts,
                   uint8_t* __restrict argb) {
    const uint8_t* const rows[4] = {src, src + stride, src + 2 * stride, src + 3 * stride};
    // By position in the 2x2 pattern.
    const uint8_t* lut[4];
    for (int i = 0; i < 4; ++i) lut[i] = luts[static_cast<int>(bayer.pattern[i])].data();
    int greens[2] = {};
    int green_count = 0;
    int red = 0;
    int blue = 0;
    for (int i = 0; i < 4; ++i) {
        switch (bayer.pattern[i]) {
            case BayerColor::kRed:
                red = i;
                break;
            case BayerColor::kBlue:
                blue = i;
                break;
            default:
                if (green_count < 2) greens[green_count++] = i;
                break;
        }
    }
    const auto sum = [&](int position, int x) __attribute__((always_inline)) {
        const int dx = position & 1;
        const int dy = position >> 1;
        // The low bits left out are worth 1.5 on average.
        return std::min(rows[dy][x + dx] + rows[dy][x + dx + 2] + rows[dy + 2][x + dx] +
                                rows[dy + 2][x + dx + 2] + 1,
                        1023);
    };
    for (int x = 0; x < width / 4 * 5; x += 5, argb += 4) {
        argb[0] = lut[blue][sum(blue, x)];
        argb[1] = lut[greens[0]][(sum(greens[0], x) + sum(greens[1], x)) >> 1];
        argb[2] = lut[red][sum(red, x)];
        argb[3] = 255;
    }
}

}  // namespace

void SoftIsp::BuildLuts(const BayerFormat& bayer, const IspParams& params) {
    if (lut_params_ == params && lut_bits_ == bayer.bits) return;
    const int size = 1 << bayer.bits;
    const int white = size - 1;
    const int black = std::clamp(black_level_.value_or(16 << (bayer.bits - 8)), 0, white - 1);

    // The gamma curve, sampled finely enough for 12 bit input.
    static const std::vector<uint8_t> kGamma = [] {
        std::vector<uint8_t> table(4096);
        for (size_t i = 0; i < table.size(); ++i) {
            table[i] = static_cast<uint8_t>(
                    std::lround(255.0 * SrgbGamma(static_cast<double>(i) / (table.size() - 1))));
        }
        return table;
    }();

    const double gains[4] = {params.red_gain * params.digital_gain, params.digital_gain,
                             params.digital_gain, params.blue_gain * params.digital_gain};
    for (int color = 0; color < 4; ++color) {
        auto& lut = luts_[color];
        lut.resize(size);
        const double scale = gains[color] / (white - black);
        for (int value = 0; value < size; ++value) {
            const double linear = std::clamp((value - black) * scale, 0.0, 1.0);
            lut[value] = kGamma[static_cast<size_t>(linear * (kGamma.size() - 1) + 0.5)];
        }
    }
    lut_params_ = params;
    lut_bits_ = bayer.bits;
}

bool SoftIsp::Process(const CaptureFormat& format, const CapturedFrame& frame,
                      const IspParams& params, I420Image* out, int scale) {
    stats_ = {};
    if (scale != 1 && scale != 2 && scale != 4) return false;
    const auto bayer = GetBayerFormat(format.fourcc);
    if (!bayer.has_value() || frame.error || frame.planes.size() != 1 ||
        format.planes.size() != 1) {
        return false;
    }
    // Whole blocks only, and an even output size.
    const uint32_t align = 2 * static_cast<uint32_t>(scale);
    const uint32_t width = format.width / align * align;
    const uint32_t height = format.height / align * align;
    if (width == 0 || height == 0) return false;
    const uint32_t row_bytes = bayer->RowBytes(width);
    const uint32_t stride = std::max(format.planes[0].bytes_per_line, row_bytes);
    const size_t needed = static_cast<size_t>(stride) * (height - 1) + row_bytes;
    if (frame.planes[0].bytes_used < needed) {
        LOG(DEBUG) << "dropping short raw frame " << frame.sequence << " ("
                   << frame.planes[0].bytes_used << " of " << needed << " bytes)";
        return false;
    }

    BuildLuts(*bayer, params);
    const int white = (1 << bayer->bits) - 1;
    const int black = std::clamp(black_level_.value_or(16 << (bayer->bits - 8)), 0, white - 1);
    const int clipped = static_cast<int>(white * kClipped);

    const int w = static_cast<int>(width);
    const int h = static_cast<int>(height);
    const int out_w = w / scale;
    const int out_h = h / scale;
    out->Resize(out_w, out_h);
    out->full_range = false;

    // The focus window, in samples; whole blocks, and room for the samples to
    // the right that are compared with.
    const auto position = [](double fraction, int size) {
        return static_cast<int>(std::clamp(fraction, 0.0, 1.0) * size) & ~1;
    };
    const int focus_left = position(focus_window_.left, w);
    const int focus_right = std::min(position(focus_window_.right, w), w - 8);
    const int focus_top = position(focus_window_.top, h);
    const int focus_bottom = position(focus_window_.bottom, h);

    // Unpacks sample row `y`; with `count`, adds it to the statistics.
    const auto unpack = [&](int y, uint16_t* dst, Worker* worker, bool count) {
        UnpackBayerRow(*bayer, frame.planes[0].data + static_cast<size_t>(y) * stride, width, dst);
        if (!count || (y / 2) % kStatsStep != 0) return;
        for (int dx = 0; dx < 2; ++dx) {
            uint64_t sum = 0;
            uint64_t over = 0;
            for (int x = dx; x < w; x += 2 * kStatsStep) {
                sum += std::max(dst[x] - black, 0);
                over += dst[x] >= clipped;
            }
            worker->sums[static_cast<int>(bayer->ColorAt(dx, y))] += sum;
            worker->clipped += over;
            worker->samples += (w - dx + 2 * kStatsStep - 1) / (2 * kStatsStep);
        }
        if (y < focus_top || y >= focus_bottom) return;
        const BayerColor first = bayer->ColorAt(0, y);
        const bool green_first = first == BayerColor::kGreenRed || first == BayerColor::kGreenBlue;
        const uint16_t* green = dst + (green_first ? 0 : 1);
        uint64_t contrast = 0;
        uint64_t brightness = 0;
        // Pairs of samples, against the noise.
        for (int x = focus_left; x < focus_right; x += 4) {
            const int a = green[x] + green[x + 2];
            const int b = green[x + 4] + green[x + 6];
            contrast += std::abs(a - b);
            brightness += std::max(a - 2 * black, 0);
        }
        worker->contrast += contrast;
        worker->brightness += brightness;
    };

    // Processes the output rows [begin, end), both even.
    const auto process = [&](Worker* worker, int begin, int end) {
        worker->raw.resize(static_cast<size_t>(w) * scale);
        worker->argb.resize(static_cast<size_t>(out_w) * 4 * kStripRows);
        if (scale == 1) worker->mosaic.resize(static_cast<size_t>(w) * (kStripRows + 2));
        for (int top = begin; top < end; top += kStripRows) {
            const int rows = std::min(kStripRows, end - top);
            if (scale == 1) {
                // The strip and one row more on both sides, each sample
                // through its lookup table.
                int first_row = -1;
                if (top > begin) {
                    // Two of them are left from the strip before.
                    std::copy_n(worker->mosaic.data() + static_cast<size_t>(kStripRows) * w, 2 * w,
                                worker->mosaic.data());
                    first_row = 1;
                }
                for (int i = first_row; i <= rows; ++i) {
                    const int y = Reflect(top + i, h);
                    const bool count =
                            top + i >= begin && top + i < end && (y / 2) % kStatsStep == 0;
                    const bool packed = bayer->packing == BayerPacking::kMipi10;
                    if (!packed || count) unpack(y, worker->raw.data(), worker, count);
                    const uint16_t* raw = worker->raw.data();
                    uint8_t* dst = worker->mosaic.data() + static_cast<size_t>(i + 1) * w;
                    const uint8_t* even = luts_[static_cast<int>(bayer->ColorAt(0, y))].data();
                    const uint8_t* odd = luts_[static_cast<int>(bayer->ColorAt(1, y))].data();
                    if (packed) {
                        LookUpPacked10(frame.planes[0].data + static_cast<size_t>(y) * stride, w,
                                       even, odd, dst);
                        continue;
                    }
                    for (int x = 0; x < w; x += 2) {
                        dst[x] = even[raw[x]];
                        dst[x + 1] = odd[raw[x + 1]];
                    }
                }
                for (int i = 0; i < rows; ++i) {
                    const uint8_t* mid = worker->mosaic.data() + static_cast<size_t>(i + 1) * w;
                    const BayerColor first = bayer->ColorAt(0, top + i);
                    const bool red_row =
                            first == BayerColor::kRed || first == BayerColor::kGreenRed;
                    const bool green_first =
                            first == BayerColor::kGreenRed || first == BayerColor::kGreenBlue;
                    DemosaicRow(mid - w, mid, mid + w, w, red_row, green_first,
                                worker->argb.data() + static_cast<size_t>(i) * out_w * 4);
                }
            } else if (scale == 4 && bayer->packing == BayerPacking::kMipi10) {
                for (int i = 0; i < rows; ++i) {
                    const int y = (top + i) * scale;
                    // Only for the statistics, of the row pairs they use.
                    for (int dy = 0; dy < scale; ++dy) {
                        if (((y + dy) / 2) % kStatsStep == 0) {
                            unpack(y + dy, worker->raw.data(), worker, true);
                        }
                    }
                    BinPackedRow4(frame.planes[0].data + static_cast<size_t>(y) * stride, stride,
                                  w, *bayer, luts_,
                                  worker->argb.data() + static_cast<size_t>(i) * out_w * 4);
                }
            } else {
                for (int i = 0; i < rows; ++i) {
                    for (int dy = 0; dy < scale; ++dy) {
                        unpack((top + i) * scale + dy,
                               worker->raw.data() + static_cast<size_t>(dy) * w, worker, true);
                    }
                    uint8_t* argb = worker->argb.data() + static_cast<size_t>(i) * out_w * 4;
                    if (scale == 2) {
                        BinRow<2>(worker->raw.data(), w, *bayer, luts_, argb);
                    } else {
                        BinRow<4>(worker->raw.data(), w, *bayer, luts_, argb);
                    }
                }
            }

            uint8_t* u = out->u() + static_cast<size_t>(top / 2) * out->uv_stride();
            uint8_t* v = out->v() + static_cast<size_t>(top / 2) * out->uv_stride();
            libyuv::ARGBToI420(worker->argb.data(), out_w * 4,
                               out->y() + static_cast<size_t>(top) * out->y_stride(),
                               out->y_stride(), u, out->uv_stride(), v, out->uv_stride(), out_w,
                               rows);
            const size_t chroma = static_cast<size_t>(out->uv_stride()) * (rows / 2);
            for (uint8_t* plane : {u, v}) {
                Saturate(plane, chroma);
            }
        }
    };

    const int threads = std::clamp(h / kMinRowsPerThread, 1,
                                   static_cast<int>(std::clamp(std::thread::hardware_concurrency(),
                                                               1u, kMaxThreads)));
    workers_.resize(threads);
    // In small turns, so that a thread on a busy core does not hold up the
    // others.
    std::atomic<int> next = 0;
    const auto work = [&](Worker* worker) {
        std::fill(std::begin(worker->sums), std::end(worker->sums), 0);
        worker->samples = worker->clipped = 0;
        worker->contrast = worker->brightness = 0;
        for (int begin; (begin = next.fetch_add(kRowsPerTurn)) < out_h;) {
            process(worker, begin, std::min(begin + kRowsPerTurn, out_h));
        }
    };
    std::vector<std::thread> pool;
    for (int i = 1; i < threads; ++i) pool.emplace_back(work, &workers_[i]);
    work(&workers_[0]);
    for (auto& thread : pool) thread.join();

    uint64_t sums[4] = {};
    uint64_t samples = 0;
    uint64_t clipped_samples = 0;
    uint64_t contrast = 0;
    uint64_t brightness = 0;
    for (const Worker& worker : workers_) {
        for (int color = 0; color < 4; ++color) sums[color] += worker.sums[color];
        samples += worker.samples;
        clipped_samples += worker.clipped;
        contrast += worker.contrast;
        brightness += worker.brightness;
    }
    if (samples > 0) {
        // A quarter of the samples are red, a quarter blue, half green.
        const double range = white - black;
        const double quarter = samples / 4.0;
        stats_.valid = true;
        stats_.red = sums[static_cast<int>(BayerColor::kRed)] / quarter / range;
        stats_.blue = sums[static_cast<int>(BayerColor::kBlue)] / quarter / range;
        stats_.green = (sums[static_cast<int>(BayerColor::kGreenRed)] +
                        sums[static_cast<int>(BayerColor::kGreenBlue)]) /
                       (2 * quarter) / range;
        stats_.saturated = static_cast<double>(clipped_samples) / samples;
        if (brightness > 0) stats_.sharpness = static_cast<double>(contrast) / brightness;
    }
    return true;
}

void DemosaicBilinear(const uint8_t* mosaic, int width, int height, const BayerFormat& format,
                      uint8_t* argb) {
    for (int y = 0; y < height; ++y) {
        const BayerColor first = format.ColorAt(0, y);
        DemosaicRow(mosaic + static_cast<size_t>(Reflect(y - 1, height)) * width,
                    mosaic + static_cast<size_t>(y) * width,
                    mosaic + static_cast<size_t>(Reflect(y + 1, height)) * width, width,
                    first == BayerColor::kRed || first == BayerColor::kGreenRed,
                    first == BayerColor::kGreenRed || first == BayerColor::kGreenBlue,
                    argb + static_cast<size_t>(y) * width * 4);
    }
}

}  // namespace aidl::android::hardware::camera::mainline
