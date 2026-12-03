#include "sigmf_json.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/waveform/sigmf.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>

static_assert(std::endian::native == std::endian::little,
              "SigMfCodec cf32_le/ci16_le requires a little-endian host");

namespace astrolabe::waveform {

namespace {

constexpr std::streamoff kMaxMetaBytes = 16LL * 1024LL * 1024LL; // 16 MiB safety cap
constexpr std::streamoff kMaxDataBytes = 1024LL * 1024LL * 1024LL; // 1 GiB safety cap

bool all_samples_finite(const std::vector<ComplexF>& samples) noexcept {
    for (const auto& s : samples) {
        if (!std::isfinite(s.real()) || !std::isfinite(s.imag())) {
            return false;
        }
    }
    return true;
}

float compute_peak_component(const std::vector<ComplexF>& samples) noexcept {
    float peak = 0.0f;
    for (const auto& s : samples) {
        peak = std::max(peak, std::max(std::abs(s.real()), std::abs(s.imag())));
    }
    return peak > 1e-12f ? peak : 1.0f;
}

Result<double> write_iq_payload(const std::string& path,
                                const std::vector<ComplexF>& samples,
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
    const auto file_size = static_cast<std::size_t>(end_pos);
    in.seekg(0, std::ios::beg);

    std::vector<ComplexF> samples;
    if (encoding == SampleEncoding::Cf32Le) {
        if (file_size % sizeof(ComplexF) != 0) {
            return make_error(ErrorCode::StorageError, "Corrupt cf32_le IQ data length");
        }
        const std::size_t n = file_size / sizeof(ComplexF);
        samples.resize(n);
        in.read(reinterpret_cast<char*>(samples.data()), static_cast<std::streamsize>(file_size));
        if (!in) {
            return make_error(ErrorCode::StorageError, "Failed reading cf32_le IQ data");
        }
    } else {
        if (file_size % (2 * sizeof(std::int16_t)) != 0) {
            return make_error(ErrorCode::StorageError, "Corrupt ci16_le IQ data length");
        }
        constexpr double kMaxCi16Scale =
            static_cast<double>(std::numeric_limits<float>::max()) / 32768.0;
        if (!std::isfinite(ci16_scale) || ci16_scale <= 0.0 || ci16_scale > kMaxCi16Scale) {
            return make_error(ErrorCode::StorageError, "Out-of-range ci16_scale in IQ metadata");
        }
        const std::size_t n = file_size / (2 * sizeof(std::int16_t));
        std::vector<std::int16_t> raw(n * 2);
        in.read(reinterpret_cast<char*>(raw.data()), static_cast<std::streamsize>(file_size));
        if (!in) {
            return make_error(ErrorCode::StorageError, "Failed reading ci16_le IQ data");
        }
        samples.resize(n);
        for (std::size_t i = 0; i < n; ++i) {
            const double re = static_cast<double>(raw[2 * i]) * ci16_scale;
            const double im = static_cast<double>(raw[2 * i + 1]) * ci16_scale;
            samples[i] = ComplexF(static_cast<float>(re), static_cast<float>(im));
        }
    }
    if (!all_samples_finite(samples)) {
        return make_error(ErrorCode::StorageError, "IQ payload contains non-finite samples");
    }
    return samples;
}

} // namespace

std::string SigMfCodec::strip_sigmf_suffix(const std::string& path) {
    const std::string meta_ext = ".sigmf-meta";
    const std::string data_ext = ".sigmf-data";
    if (path.size() >= meta_ext.size() &&
        path.compare(path.size() - meta_ext.size(), meta_ext.size(), meta_ext) == 0) {
        return path.substr(0, path.size() - meta_ext.size());
    }
    if (path.size() >= data_ext.size() &&
        path.compare(path.size() - data_ext.size(), data_ext.size(), data_ext) == 0) {
        return path.substr(0, path.size() - data_ext.size());
    }
    return path;
}

Result<std::string> SigMfCodec::save(const std::string& path_or_stem,
                                     const IdealBasebandWaveform& waveform,
                                     SampleEncoding encoding) {
    const std::string stem = strip_sigmf_suffix(trim(path_or_stem));
    if (stem.empty()) {
        return make_error(ErrorCode::InvalidArgument, "SigMF output path cannot be empty");
    }
    if (waveform.samples.empty() || !std::isfinite(waveform.sample_rate_hz) ||
        waveform.sample_rate_hz <= 0.0 || !std::isfinite(waveform.occupied_bw_hz) ||
        waveform.occupied_bw_hz < 0.0 || !std::isfinite(waveform.papr_db) ||
        waveform.num_channels == 0 || waveform.num_channels > 16 ||
        (waveform.samples.size() % waveform.num_channels != 0) ||
        !all_samples_finite(waveform.samples)) {
        return make_error(ErrorCode::InvalidArgument,
                          "Cannot save invalid, non-finite, or empty waveform to SigMF");
    }

    const std::string meta_path = stem + ".sigmf-meta";
    const std::string data_path = stem + ".sigmf-data";

    namespace fs = std::filesystem;
    const auto parent = fs::path(meta_path).parent_path();
    if (!parent.empty()) {
        std::error_code ec;
        fs::create_directories(parent, ec);
    }

    // 1. Write binary sample payload
    auto scale_res = write_iq_payload(data_path, waveform.samples, encoding);
    if (!scale_res) {
        return std::unexpected(scale_res.error());
    }
    const double ci16_scale = *scale_res;

    // 2. Write SigMF v1.2 JSON metadata with Astrolabe extension fields & packet marker.
    // packet_samples is always expressed per-channel.
    const std::size_t pkt_samples =
        waveform.packet_samples > 0 ? waveform.packet_samples
                                    : (waveform.samples.size() / waveform.num_channels);
    std::ostringstream js;
    js.imbue(std::locale::classic());
    js << std::setprecision(12);
    js << "{\n"
       << "  \"global\": {\n"
       << "    \"core:datatype\": \""
       << (encoding == SampleEncoding::Cf32Le ? "cf32_le" : "ci16_le") << "\",\n"
       << "    \"core:sample_rate\": " << waveform.sample_rate_hz << ",\n"
       << "    \"core:version\": \"1.2.0\",\n"
       << "    \"core:description\": \"" << detail::json_escape(waveform.description) << "\",\n"
       << "    \"astrolabe:standard\": \"" << detail::json_escape(waveform.standard_name) << "\",\n"
       << "    \"astrolabe:occupied_bw_hz\": " << waveform.occupied_bw_hz << ",\n"
       << "    \"astrolabe:papr_db\": " << waveform.papr_db << ",\n"
       << "    \"astrolabe:num_channels\": " << waveform.num_channels << ",\n"
       << "    \"astrolabe:packet_samples\": " << pkt_samples << ",\n"
       << "    \"astrolabe:idle_samples\": " << waveform.idle_samples << ",\n"
       << "    \"astrolabe:ci16_scale\": " << ci16_scale << "\n"
       << "  },\n"
       << "  \"captures\": [\n"
       << "    {\n"
       << "      \"core:sample_start\": 0\n"
       << "    }\n"
       << "  ],\n"
       << "  \"annotations\": [\n"
       << "    {\n"
       << "      \"core:sample_start\": 0,\n"
       << "      \"core:sample_count\": " << pkt_samples << ",\n"
       << "      \"core:label\": \"active_packet\"\n"
       << "    }\n"
       << "  ]\n"
       << "}\n";

    std::ofstream meta_out(meta_path, std::ios::binary | std::ios::trunc);
    if (!meta_out) {
        return make_error(ErrorCode::StorageError, "Failed to open SigMF meta file: " + meta_path);
    }
    const std::string meta_str = js.str();
    meta_out.write(meta_str.data(), static_cast<std::streamsize>(meta_str.size()));
    if (!meta_out) {
        return make_error(ErrorCode::StorageError, "Failed writing SigMF meta: " + meta_path);
    }
    return meta_path;
}

Result<IdealBasebandWaveform> SigMfCodec::load(const std::string& path_or_stem) {
    const std::string stem = strip_sigmf_suffix(trim(path_or_stem));
    if (stem.empty()) {
        return make_error(ErrorCode::InvalidArgument, "SigMF input path cannot be empty");
    }
    const std::string meta_path = stem + ".sigmf-meta";
    const std::string data_path = stem + ".sigmf-data";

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

    detail::SigMfGlobalFields fields;
    if (!detail::parse_sigmf_global_json(json, fields)) {
        return make_error(ErrorCode::StorageError, "Malformed SigMF JSON metadata in: " + meta_path);
    }

    auto get_str = [&](const std::string& k) -> std::optional<std::string> {
        auto it = fields.strings.find(k);
        return (it != fields.strings.end()) ? std::optional<std::string>(it->second) : std::nullopt;
    };
    auto get_num = [&](const std::string& k) -> std::optional<double> {
        auto it = fields.numbers.find(k);
        return (it != fields.numbers.end()) ? std::optional<double>(it->second) : std::nullopt;
    };

    const auto datatype = get_str("core:datatype");
    const auto srate = get_num("core:sample_rate");
    if (!datatype || !srate || !std::isfinite(*srate) || *srate <= 0.0 || *srate > 10.0e9) {
        return make_error(ErrorCode::StorageError, "Invalid SigMF metadata fields in: " + meta_path);
    }

    const double num_ch_f = get_num("astrolabe:num_channels").value_or(1.0);
    const double pkt_s_f = get_num("astrolabe:packet_samples").value_or(0.0);
    const double idle_s_f = get_num("astrolabe:idle_samples").value_or(0.0);
    if (!std::isfinite(num_ch_f) || std::trunc(num_ch_f) != num_ch_f ||
        num_ch_f < 1.0 || num_ch_f > 16.0 ||
        !std::isfinite(pkt_s_f) || std::trunc(pkt_s_f) != pkt_s_f ||
        pkt_s_f < 0.0 || pkt_s_f > 2.0e8 ||
        !std::isfinite(idle_s_f) || std::trunc(idle_s_f) != idle_s_f ||
        idle_s_f < 0.0 || idle_s_f > 2.0e8) {
        return make_error(ErrorCode::StorageError, "Out-of-range SigMF metadata counts in: " + meta_path);
    }

    IdealBasebandWaveform wf;
    wf.sample_rate_hz = *srate;
    wf.description = get_str("core:description").value_or("");
    wf.standard_name = get_str("astrolabe:standard").value_or("CUSTOM");
    wf.occupied_bw_hz = get_num("astrolabe:occupied_bw_hz").value_or(0.0);
    wf.papr_db = get_num("astrolabe:papr_db").value_or(0.0);
    wf.num_channels = static_cast<std::size_t>(num_ch_f);
    wf.packet_samples = static_cast<std::size_t>(pkt_s_f);
    wf.idle_samples = static_cast<std::size_t>(idle_s_f);
    const double ci16_scale = get_num("astrolabe:ci16_scale").value_or(1.0 / 32767.0);
    if (!std::isfinite(wf.occupied_bw_hz) || wf.occupied_bw_hz < 0.0 ||
        !std::isfinite(wf.papr_db) || !std::isfinite(ci16_scale) || ci16_scale <= 0.0) {
        return make_error(ErrorCode::StorageError, "Invalid numeric SigMF metadata in: " + meta_path);
    }

    SampleEncoding enc = SampleEncoding::Cf32Le;
    if (*datatype == "cf32_le") {
        enc = SampleEncoding::Cf32Le;
    } else if (*datatype == "ci16_le") {
        enc = SampleEncoding::Ci16Le;
    } else {
        return make_error(ErrorCode::NotSupported, "Unsupported SigMF datatype: " + *datatype);
    }

    auto samples_res = read_iq_payload(data_path, enc, ci16_scale);
    if (!samples_res) {
        return std::unexpected(samples_res.error());
    }
    wf.samples = std::move(*samples_res);

    if (wf.samples.size() < wf.num_channels || (wf.samples.size() % wf.num_channels != 0)) {
        return make_error(ErrorCode::StorageError,
                          "SigMF sample count is not a non-zero multiple of num_channels");
    }
    const std::size_t samples_per_channel = wf.samples.size() / wf.num_channels;
    if (wf.packet_samples > samples_per_channel ||
        (wf.packet_samples > 0 && wf.idle_samples > samples_per_channel - wf.packet_samples) ||
        (wf.packet_samples == 0 && wf.idle_samples > samples_per_channel)) {
        return make_error(ErrorCode::StorageError,
                          "SigMF packet_samples/idle_samples exceed per-channel sample count");
    }
    if (wf.packet_samples == 0) {
        wf.packet_samples = samples_per_channel;
    }
    return wf;
}

Result<void> SigMfCodec::export_raw(const std::string& raw_path,
                                    const IdealBasebandWaveform& waveform,
                                    SampleEncoding encoding) {
    if (trim(raw_path).empty() || waveform.samples.empty() || !all_samples_finite(waveform.samples)) {
        return make_error(ErrorCode::InvalidArgument, "Invalid path or non-finite/empty waveform");
    }
    auto r = write_iq_payload(raw_path, waveform.samples, encoding);
    if (!r) {
        return std::unexpected(r.error());
    }
    return {};
}

Result<IdealBasebandWaveform> SigMfCodec::import_raw(const std::string& raw_path,
                                                     double sample_rate_hz,
                                                     SampleEncoding encoding) {
    if (trim(raw_path).empty() || !std::isfinite(sample_rate_hz) || sample_rate_hz <= 0.0 ||
        sample_rate_hz > 10.0e9) {
        return make_error(ErrorCode::InvalidArgument, "Valid raw path and positive sample_rate_hz required");
    }
    auto samples_res = read_iq_payload(raw_path, encoding, 1.0 / 32767.0);
    if (!samples_res) {
        return std::unexpected(samples_res.error());
    }

    IdealBasebandWaveform wf;
    wf.standard_name = "RAW";
    wf.description = "Imported raw IQ";
    wf.sample_rate_hz = sample_rate_hz;
    wf.samples = std::move(*samples_res);
    wf.packet_samples = wf.samples.size();

    // Enforce Sacred Baseband TX Contract: normalize non-zero imported IQ to unit-RMS and compute PAPR.
    double sum_p = 0.0;
    double peak_p = 0.0;
    for (const auto& s : wf.samples) {
        const double p = static_cast<double>(s.real()) * s.real() +
                         static_cast<double>(s.imag()) * s.imag();
        sum_p += p;
        peak_p = std::max(peak_p, p);
    }
    const double mean_p = sum_p / static_cast<double>(wf.samples.size());
    if (!(mean_p > 1e-20)) {
        return make_error(ErrorCode::InvalidArgument,
                          "Cannot import all-zero raw IQ file as unit-RMS waveform");
    }
    const auto inv_rms = static_cast<float>(1.0 / std::sqrt(mean_p));
    for (auto& s : wf.samples) {
        s *= inv_rms;
    }
    wf.papr_db = 10.0 * std::log10(std::max(1.0, peak_p / mean_p));
    return wf;
}

} // namespace astrolabe::waveform
