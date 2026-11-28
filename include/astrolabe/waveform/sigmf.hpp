#pragma once

#include <astrolabe/core/types.hpp>

#include <string>

namespace astrolabe::waveform {

enum class SampleEncoding {
    Cf32Le, // 32-bit IEEE float interleaved I/Q little-endian
    Ci16Le, // 16-bit signed integer interleaved I/Q little-endian (scaled with peak factor)
};

// Native SigMF (Signal Metadata Format v1.2) + raw interleaved binary codec.
// Given a base path (e.g. "ble1m_prbs9" or "ble1m_prbs9.sigmf-meta"), reads/writes:
//   - <stem>.sigmf-meta  (standard SigMF JSON with Astrolabe RF waveform metadata & packet markers)
//   - <stem>.sigmf-data  (contiguous binary IQ samples)
class SigMfCodec {
public:
    // Save IdealBasebandWaveform to a SigMF pair (<stem>.sigmf-meta + <stem>.sigmf-data).
    // Returns the written .sigmf-meta file path.
    [[nodiscard]] static Result<std::string> save(
        const std::string& path_or_stem,
        const IdealBasebandWaveform& waveform,
        SampleEncoding encoding = SampleEncoding::Cf32Le);

    // Load IdealBasebandWaveform from a SigMF pair (.sigmf-meta / .sigmf-data or stem).
    [[nodiscard]] static Result<IdealBasebandWaveform> load(const std::string& path_or_stem);

    // Import/export raw headerless interleaved IQ binary (.cf32 / .sc16).
    [[nodiscard]] static Result<void> export_raw(
        const std::string& raw_path,
        const IdealBasebandWaveform& waveform,
        SampleEncoding encoding = SampleEncoding::Cf32Le);

    [[nodiscard]] static Result<IdealBasebandWaveform> import_raw(
        const std::string& raw_path,
        double sample_rate_hz,
        SampleEncoding encoding = SampleEncoding::Cf32Le);

    // Normalize any path (.sigmf-meta, .sigmf-data, or bare stem) to stem without SigMF suffix.
    [[nodiscard]] static std::string strip_sigmf_suffix(const std::string& path);
};

} // namespace astrolabe::waveform
