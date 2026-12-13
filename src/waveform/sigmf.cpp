#include "sigmf_json.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/waveform/sigmf.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <span>
#include <string>
#include <utility>
#include <vector>

static_assert(std::endian::native == std::endian::little,
              "SigMfCodec cf32_le/ci16_le requires a little-endian host");

namespace astrolabe::waveform {

namespace {

constexpr std::streamoff kMaxMetaBytes = 16LL * 1024LL * 1024LL;    // 16 MiB safety cap
constexpr std::streamoff kMaxDataBytes = 1024LL * 1024LL * 1024LL;  // 1 GiB safety cap

[[nodiscard]] bool all_samples_finite(std::span<const ComplexF> samples) noexcept {
    for (const auto& s : samples) {
        if (!std::isfinite(s.real()) || !std::isfinite(s.imag())) return false;
    }
    return true;
}

[[nodiscard]] float compute_peak_component(std::span<const ComplexF> samples) noexcept {
    float peak = 0.0f;
    for (const auto& s : samples) {
        peak = std::max(peak, std::max(std::abs(s.real()), std::abs(s.imag())));
    }
    return peak > 1e-12f ? peak : 1.0f;
}

[[nodiscard]] std::vector<ComplexF> interleave_channels(std::span<const ComplexF> planar,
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

[[nodiscard]] std::vector<ComplexF> deinterleave_channels(std::span<const ComplexF> interleaved,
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

[[nodiscard]] Result<double> write_iq_payload(const std::string& path,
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
    if (!out) {
        return make_error(ErrorCode::StorageError, "Failed writing IQ payload: " + path);
    }
    return ci16_scale;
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

[[nodiscard]] Result<std::vector<ComplexF>> read_iq_payload(const std::string& path,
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

[[nodiscard]] Result<std::string> read_meta_file(const std::string& meta_path) {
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

struct ParsedSigMfMeta {
    IdealBasebandWaveform wf;
    SampleEncoding encoding{SampleEncoding::Cf32Le};
    double ci16_scale{1.0 / 32767.0};
    bool planar_layout{false};
    bool is_external_sigmf{false};
    bool has_papr_db{false};
};

struct SigMfCountFields {
    std::size_t num_channels{1};
    std::size_t packet_samples{0};
    std::size_t idle_samples{0};
    bool planar_layout{false};
};

[[nodiscard]] bool is_valid_count_field(double v, double min_v, double max_v) noexcept {
    return std::isfinite(v) && std::trunc(v) == v && v >= min_v && v <= max_v;
}

[[nodiscard]] Result<SigMfCountFields> parse_sigmf_count_fields(
    const detail::SigMfGlobalFields& fields,
    const std::string& meta_path) {
    const auto astro_ch = fields.find_num("astrolabe:num_channels");
    const auto core_ch = fields.find_num("core:num_channels");
    if (astro_ch && core_ch && *astro_ch != *core_ch) {
        return make_error(ErrorCode::StorageError,
                          "Conflicting core:num_channels and astrolabe:num_channels: " + meta_path);
    }
    const double num_ch_f = astro_ch.value_or(core_ch.value_or(1.0));
    const double pkt_s_f = fields.find_num("astrolabe:packet_samples").value_or(0.0);
    const double idle_s_f = fields.find_num("astrolabe:idle_samples").value_or(0.0);
    if (!is_valid_count_field(num_ch_f, 1.0, 16.0) ||
        !is_valid_count_field(pkt_s_f, 0.0, 2.0e8) ||
        !is_valid_count_field(idle_s_f, 0.0, 2.0e8)) {
        return make_error(ErrorCode::StorageError,
                          "Out-of-range SigMF metadata counts in: " + meta_path);
    }
    const std::string layout = fields.find_str("astrolabe:channel_layout").value_or("interleaved");
    if (layout != "interleaved" && layout != "planar") {
        return make_error(ErrorCode::StorageError,
                          "Unsupported astrolabe:channel_layout in: " + meta_path);
    }
    return SigMfCountFields{static_cast<std::size_t>(num_ch_f), static_cast<std::size_t>(pkt_s_f),
                            static_cast<std::size_t>(idle_s_f), layout == "planar"};
}

[[nodiscard]] Result<ParsedSigMfMeta> parse_sigmf_meta_fields(
    const detail::SigMfGlobalFields& fields,
    const std::string& meta_path) {
    const auto datatype = fields.find_str("core:datatype");
    const auto srate_hz = fields.find_num("core:sample_rate");
    if (!datatype || !srate_hz || !std::isfinite(*srate_hz) || *srate_hz <= 0.0 ||
        *srate_hz > 10.0e9) {
        return make_error(ErrorCode::StorageError, "Invalid SigMF metadata fields in: " + meta_path);
    }
    auto counts = parse_sigmf_count_fields(fields, meta_path);
    if (!counts) return std::unexpected(counts.error());

    ParsedSigMfMeta out;
    if (*datatype == "cf32_le") {
        out.encoding = SampleEncoding::Cf32Le;
    } else if (*datatype == "ci16_le") {
        out.encoding = SampleEncoding::Ci16Le;
    } else {
        return make_error(ErrorCode::NotSupported, "Unsupported SigMF datatype: " + *datatype);
    }
    const auto std_str = fields.find_str("astrolabe:standard");
    const auto papr_num = fields.find_num("astrolabe:papr_db");
    out.is_external_sigmf = !std_str.has_value();
    out.has_papr_db = papr_num.has_value();
    out.planar_layout = counts->planar_layout;
    out.ci16_scale = fields.find_num("astrolabe:ci16_scale").value_or(1.0 / 32767.0);
    out.wf.sample_rate_hz = *srate_hz;
    out.wf.description = fields.find_str("core:description").value_or("");
    out.wf.standard_name = std_str.value_or("CUSTOM");
    out.wf.occupied_bw_hz = fields.find_num("astrolabe:occupied_bw_hz").value_or(0.0);
    out.wf.papr_db = papr_num.value_or(0.0);
    out.wf.num_channels = counts->num_channels;
    out.wf.packet_samples = counts->packet_samples;
    out.wf.idle_samples = counts->idle_samples;
    if (!std::isfinite(out.wf.occupied_bw_hz) || out.wf.occupied_bw_hz < 0.0 ||
        !std::isfinite(out.wf.papr_db) || !std::isfinite(out.ci16_scale) || out.ci16_scale <= 0.0) {
        return make_error(ErrorCode::StorageError,
                          "Invalid numeric SigMF metadata in: " + meta_path);
    }
    return out;
}

[[nodiscard]] Result<void> finalize_active_waveform_power(IdealBasebandWaveform& wf,
                                                          std::size_t samples_per_channel,
                                                          bool normalize_unit_rms,
                                                          bool compute_papr) {
    double sum_p = 0.0;
    double peak_p = 0.0;
    const std::size_t active_total = wf.num_channels * wf.packet_samples;
    for (std::size_t ch = 0; ch < wf.num_channels; ++ch) {
        const ComplexF* ch_ptr = wf.samples.data() + ch * samples_per_channel;
        for (std::size_t i = 0; i < wf.packet_samples; ++i) {
            const double re = static_cast<double>(ch_ptr[i].real());
            const double im = static_cast<double>(ch_ptr[i].imag());
            const double p = re * re + im * im;
            sum_p += p;
            peak_p = std::max(peak_p, p);
        }
    }
    const double mean_p =
        (active_total > 0) ? (sum_p / static_cast<double>(active_total)) : 0.0;
    if (!(mean_p > 1e-20)) {
        return make_error(ErrorCode::InvalidArgument,
                          "Active waveform contains all-zero IQ samples");
    }
    if (normalize_unit_rms) {
        const auto inv_rms = static_cast<float>(1.0 / std::sqrt(mean_p));
        for (auto& s : wf.samples) s *= inv_rms;
        if (!all_samples_finite(wf.samples)) {
            return make_error(ErrorCode::InvalidArgument,
                              "Normalized waveform exceeded float dynamic range");
        }
    }
    if (compute_papr) {
        wf.papr_db = 10.0 * std::log10(std::max(1.0, peak_p / mean_p));
    }
    return {};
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
    if (const auto parent = std::filesystem::path(meta_path).parent_path(); !parent.empty()) {
        std::error_code ec;
        std::filesystem::create_directories(parent, ec);
    }

    std::vector<ComplexF> interleaved_buf;
    std::span<const ComplexF> disk_samples(waveform.samples);
    if (waveform.num_channels > 1) {
        interleaved_buf = interleave_channels(waveform.samples, waveform.num_channels);
        disk_samples = interleaved_buf;
    }
    auto scale_res = write_iq_payload(data_path, disk_samples, encoding);
    if (!scale_res) return std::unexpected(scale_res.error());

    const std::size_t pkt_samples =
        waveform.packet_samples > 0 ? waveform.packet_samples
                                    : (waveform.samples.size() / waveform.num_channels);
    const std::string meta_str =
        detail::format_sigmf_meta_json(waveform, encoding, pkt_samples, *scale_res);
    std::ofstream meta_out(meta_path, std::ios::binary | std::ios::trunc);
    if (!meta_out) {
        return make_error(ErrorCode::StorageError, "Failed to open SigMF meta file: " + meta_path);
    }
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

    auto json_res = read_meta_file(meta_path);
    if (!json_res) return std::unexpected(json_res.error());
    detail::SigMfGlobalFields fields;
    if (!detail::parse_sigmf_global_json(*json_res, fields)) {
        return make_error(ErrorCode::StorageError, "Malformed SigMF JSON metadata in: " + meta_path);
    }
    auto parsed_res = parse_sigmf_meta_fields(fields, meta_path);
    if (!parsed_res) return std::unexpected(parsed_res.error());
    auto parsed = std::move(*parsed_res);

    auto samples_res = read_iq_payload(data_path, parsed.encoding, parsed.ci16_scale);
    if (!samples_res) return std::unexpected(samples_res.error());
    if (samples_res->size() < parsed.wf.num_channels ||
        (samples_res->size() % parsed.wf.num_channels != 0)) {
        return make_error(ErrorCode::StorageError,
                          "SigMF sample count is not a non-zero multiple of num_channels");
    }
    parsed.wf.samples = (parsed.wf.num_channels > 1 && !parsed.planar_layout)
                            ? deinterleave_channels(*samples_res, parsed.wf.num_channels)
                            : std::move(*samples_res);

    const std::size_t samples_per_channel = parsed.wf.samples.size() / parsed.wf.num_channels;
    if (parsed.wf.packet_samples > samples_per_channel ||
        (parsed.wf.packet_samples > 0 &&
         parsed.wf.idle_samples > samples_per_channel - parsed.wf.packet_samples) ||
        (parsed.wf.packet_samples == 0 && parsed.wf.idle_samples > samples_per_channel)) {
        return make_error(ErrorCode::StorageError,
                          "SigMF packet_samples/idle_samples exceed per-channel sample count");
    }
    if (parsed.wf.packet_samples == 0) parsed.wf.packet_samples = samples_per_channel;
    if (auto pwr_ok = finalize_active_waveform_power(
            parsed.wf, samples_per_channel, parsed.is_external_sigmf, !parsed.has_papr_db);
        !pwr_ok) {
        return std::unexpected(pwr_ok.error());
    }
    return std::move(parsed.wf);
}

Result<void> SigMfCodec::export_raw(const std::string& raw_path,
                                    const IdealBasebandWaveform& waveform,
                                    SampleEncoding encoding) {
    if (trim(raw_path).empty() || waveform.samples.empty() ||
        !all_samples_finite(waveform.samples)) {
        return make_error(ErrorCode::InvalidArgument, "Invalid path or non-finite/empty waveform");
    }
    auto r = write_iq_payload(raw_path, waveform.samples, encoding);
    if (!r) return std::unexpected(r.error());
    return {};
}

Result<IdealBasebandWaveform> SigMfCodec::import_raw(const std::string& raw_path,
                                                     double sample_rate_hz,
                                                     SampleEncoding encoding) {
    if (trim(raw_path).empty() || !std::isfinite(sample_rate_hz) || sample_rate_hz <= 0.0 ||
        sample_rate_hz > 10.0e9) {
        return make_error(ErrorCode::InvalidArgument,
                          "Valid raw path and positive sample_rate_hz required");
    }
    auto samples_res = read_iq_payload(raw_path, encoding, 1.0 / 32767.0);
    if (!samples_res) return std::unexpected(samples_res.error());

    IdealBasebandWaveform wf;
    wf.standard_name = "RAW";
    wf.description = "Imported raw IQ";
    wf.sample_rate_hz = sample_rate_hz;
    wf.samples = std::move(*samples_res);
    wf.packet_samples = wf.samples.size();
    if (auto pwr_ok = finalize_active_waveform_power(wf, wf.samples.size(), true, true); !pwr_ok) {
        return std::unexpected(pwr_ok.error());
    }
    return wf;
}

} // namespace astrolabe::waveform
