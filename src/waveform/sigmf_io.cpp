#include "sigmf_io.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <limits>
#include <span>
#include <string>
#include <vector>

static_assert(std::endian::native == std::endian::little,
              "SigMfCodec cf32_le/ci16_le requires a little-endian host");

namespace astrolabe::waveform::detail {

namespace {

constexpr std::streamoff kMaxMetaBytes = 16LL * 1024LL * 1024LL;   // 16 MiB safety cap
constexpr std::streamoff kMaxDataBytes = 1024LL * 1024LL * 1024LL; // 1 GiB safety cap

[[nodiscard]] float compute_peak_component(std::span<const ComplexF> samples) noexcept {
    float peak = 0.0f;
    for (const auto& s : samples) {
        peak = std::max(peak, std::max(std::abs(s.real()), std::abs(s.imag())));
    }
    return peak > 1e-12f ? peak : 1.0f;
}

[[nodiscard]] Result<std::vector<ComplexF>> read_cf32_payload(std::ifstream& in,
                                                              std::size_t file_size_bytes) {
    if (file_size_bytes % sizeof(ComplexF) != 0) {
        return make_error(ErrorCode::StorageError, "Corrupt cf32_le IQ data length");
    }
    std::vector<ComplexF> samples(file_size_bytes / sizeof(ComplexF));
    in.read(reinterpret_cast<char*>(samples.data()), static_cast<std::streamsize>(file_size_bytes));
    if (!in) {
        return make_error(ErrorCode::StorageError, "Failed reading cf32_le IQ data");
    }
    return samples;
}

[[nodiscard]] Result<std::vector<ComplexF>> read_ci16_payload(std::ifstream& in,
                                                              std::size_t file_size_bytes,
                                                              double ci16_scale) {
    if (file_size_bytes % (2 * sizeof(std::int16_t)) != 0) {
        return make_error(ErrorCode::StorageError, "Corrupt ci16_le IQ data length");
    }
    constexpr double kMaxCi16Scale =
        static_cast<double>(std::numeric_limits<float>::max()) / 32768.0;
    if (!std::isfinite(ci16_scale) || ci16_scale <= 0.0 || ci16_scale > kMaxCi16Scale) {
        return make_error(ErrorCode::StorageError, "Out-of-range ci16_scale in IQ metadata");
    }
    const std::size_t n = file_size_bytes / (2 * sizeof(std::int16_t));
    std::vector<std::int16_t> raw(n * 2);
    in.read(reinterpret_cast<char*>(raw.data()), static_cast<std::streamsize>(file_size_bytes));
    if (!in) {
        return make_error(ErrorCode::StorageError, "Failed reading ci16_le IQ data");
    }
    std::vector<ComplexF> samples(n);
    for (std::size_t i = 0; i < n; ++i) {
        samples[i] = ComplexF(static_cast<float>(static_cast<double>(raw[2 * i]) * ci16_scale),
                              static_cast<float>(static_cast<double>(raw[2 * i + 1]) * ci16_scale));
    }
    return samples;
}

} // namespace

bool all_samples_finite(std::span<const ComplexF> samples) noexcept {
    for (const auto& s : samples) {
        const float re = s.real();
        const float im = s.imag();
        if (!std::isfinite(re) || !std::isfinite(im) || !std::isfinite(re * re + im * im)) {
            return false;
        }
    }
    return true;
}

std::vector<ComplexF> interleave_channels(std::span<const ComplexF> planar,
                                          std::size_t num_channels) {
    const std::size_t per_ch = planar.size() / num_channels;
    std::vector<ComplexF> out(planar.size());
    for (std::size_t i = 0; i < per_ch; ++i) {
        for (std::size_t ch = 0; ch < num_channels; ++ch) {
            out[i * num_channels + ch] = planar[ch * per_ch + i];
        }
    }
    return out;
}

std::vector<ComplexF> deinterleave_channels(std::span<const ComplexF> interleaved,
                                            std::size_t num_channels) {
    const std::size_t per_ch = interleaved.size() / num_channels;
    std::vector<ComplexF> out(interleaved.size());
    for (std::size_t i = 0; i < per_ch; ++i) {
        for (std::size_t ch = 0; ch < num_channels; ++ch) {
            out[ch * per_ch + i] = interleaved[i * num_channels + ch];
        }
    }
    return out;
}

Result<double> write_iq_payload(const std::string& path,
                                std::span<const ComplexF> samples,
                                SampleEncoding encoding) {
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    if (!out) {
        return make_error(ErrorCode::StorageError, "Failed to open IQ output file: " + path);
    }
    double ci16_scale = 1.0;
    if (encoding == SampleEncoding::Cf32Le) {
        out.write(reinterpret_cast<const char*>(samples.data()),
                  static_cast<std::streamsize>(samples.size() * sizeof(ComplexF)));
    } else {
        const float peak = compute_peak_component(samples);
        ci16_scale = static_cast<double>(peak) / 32767.0;
        const float inv_scale = 32767.0f / peak;
        std::vector<std::int16_t> buf(samples.size() * 2);
        for (std::size_t i = 0; i < samples.size(); ++i) {
            buf[2 * i] = static_cast<std::int16_t>(
                std::clamp(std::round(samples[i].real() * inv_scale), -32767.0f, 32767.0f));
            buf[2 * i + 1] = static_cast<std::int16_t>(
                std::clamp(std::round(samples[i].imag() * inv_scale), -32767.0f, 32767.0f));
        }
        out.write(reinterpret_cast<const char*>(buf.data()),
                  static_cast<std::streamsize>(buf.size() * sizeof(std::int16_t)));
    }
    out.flush();
    out.close();
    if (!out) {
        return make_error(ErrorCode::StorageError, "Failed writing IQ payload: " + path);
    }
    return ci16_scale;
}

Result<std::vector<ComplexF>> read_iq_payload(const std::string& path,
                                              SampleEncoding encoding,
                                              double ci16_scale) {
    std::ifstream in(path, std::ios::binary | std::ios::ate);
    if (!in) {
        return make_error(ErrorCode::StorageError, "Cannot open IQ data file: " + path);
    }
    const auto end_pos = in.tellg();
    if (end_pos <= 0 || end_pos > kMaxDataBytes) {
        return make_error(ErrorCode::StorageError, "Empty or oversized IQ data file: " + path);
    }
    const auto file_size_bytes = static_cast<std::size_t>(end_pos);
    in.seekg(0, std::ios::beg);

    auto samples_res = (encoding == SampleEncoding::Cf32Le)
                           ? read_cf32_payload(in, file_size_bytes)
                           : read_ci16_payload(in, file_size_bytes, ci16_scale);
    if (!samples_res) return samples_res;
    if (!all_samples_finite(*samples_res)) {
        return make_error(ErrorCode::StorageError, "IQ payload contains non-finite samples");
    }
    return samples_res;
}

Result<std::string> read_meta_file(const std::string& meta_path) {
    std::ifstream meta_in(meta_path, std::ios::binary | std::ios::ate);
    if (!meta_in) {
        return make_error(ErrorCode::StorageError, "Cannot open SigMF metadata: " + meta_path);
    }
    const auto meta_end = meta_in.tellg();
    if (meta_end <= 0 || meta_end > kMaxMetaBytes) {
        return make_error(ErrorCode::StorageError,
                          "Empty or oversized SigMF metadata file: " + meta_path);
    }
    std::string json(static_cast<std::size_t>(meta_end), '\0');
    meta_in.seekg(0, std::ios::beg);
    meta_in.read(json.data(), static_cast<std::streamsize>(json.size()));
    if (!meta_in || meta_in.gcount() != static_cast<std::streamsize>(json.size())) {
        return make_error(ErrorCode::StorageError, "Failed reading SigMF metadata: " + meta_path);
    }
    return json;
}

} // namespace astrolabe::waveform::detail
