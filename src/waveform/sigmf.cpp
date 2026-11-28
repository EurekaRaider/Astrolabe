#include <astrolabe/waveform/sigmf.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace astrolabe::waveform {

namespace {

std::string json_escape(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 8);
    for (char c : s) {
        switch (c) {
        case '"': out += "\\\""; break;
        case '\\': out += "\\\\"; break;
        case '\n': out += "\\n"; break;
        case '\r': out += "\\r"; break;
        case '\t': out += "\\t"; break;
        default: out.push_back(c); break;
        }
    }
    return out;
}

// Lightweight targeted JSON field extractor for SigMF metadata (zero external JSON deps).
std::optional<std::string> extract_json_string(const std::string& json, const std::string& key) {
    const std::string needle = "\"" + key + "\"";
    auto pos = json.find(needle);
    if (pos == std::string::npos) return std::nullopt;
    pos = json.find(':', pos + needle.size());
    if (pos == std::string::npos) return std::nullopt;
    pos = json.find('"', pos + 1);
    if (pos == std::string::npos) return std::nullopt;
    ++pos;
    std::string val;
    while (pos < json.size()) {
        const char c = json[pos++];
        if (c == '\\' && pos < json.size()) {
            const char esc = json[pos++];
            switch (esc) {
            case 'n': val.push_back('\n'); break;
            case 'r': val.push_back('\r'); break;
            case 't': val.push_back('\t'); break;
            default: val.push_back(esc); break;
            }
        } else if (c == '"') {
            return val;
        } else {
            val.push_back(c);
        }
    }
    return std::nullopt;
}

std::optional<double> extract_json_number(const std::string& json, const std::string& key) {
    const std::string needle = "\"" + key + "\"";
    auto pos = json.find(needle);
    if (pos == std::string::npos) return std::nullopt;
    pos = json.find(':', pos + needle.size());
    if (pos == std::string::npos) return std::nullopt;
    ++pos;
    while (pos < json.size() && std::isspace(static_cast<unsigned char>(json[pos]))) {
        ++pos;
    }
    std::size_t end = pos;
    while (end < json.size() &&
           (std::isdigit(static_cast<unsigned char>(json[end])) || json[end] == '-' ||
            json[end] == '+' || json[end] == '.' || json[end] == 'e' || json[end] == 'E')) {
        ++end;
    }
    if (end == pos) return std::nullopt;
    try {
        return std::stod(json.substr(pos, end - pos));
    } catch (...) {
        return std::nullopt;
    }
}

float compute_peak_component(const std::vector<ComplexF>& samples) {
    float peak = 0.0f;
    for (const auto& s : samples) {
        peak = std::max(peak, std::max(std::abs(s.real()), std::abs(s.imag())));
    }
    return peak > 1e-12f ? peak : 1.0f;
}

} // namespace

std::string SigMfCodec::strip_sigmf_suffix(const std::string& path) {
    const std::string meta_ext = ".sigmf-meta";
    const std::string data_ext = ".sigmf-data";
    if (path.size() > meta_ext.size() &&
        path.compare(path.size() - meta_ext.size(), meta_ext.size(), meta_ext) == 0) {
        return path.substr(0, path.size() - meta_ext.size());
    }
    if (path.size() > data_ext.size() &&
        path.compare(path.size() - data_ext.size(), data_ext.size(), data_ext) == 0) {
        return path.substr(0, path.size() - data_ext.size());
    }
    return path;
}

Result<std::string> SigMfCodec::save(const std::string& path_or_stem,
                                     const IdealBasebandWaveform& waveform,
                                     SampleEncoding encoding) {
    if (waveform.samples.empty() || waveform.sample_rate_hz <= 0.0) {
        return make_error(ErrorCode::InvalidArgument, "Cannot save empty waveform to SigMF");
    }

    const std::string stem = strip_sigmf_suffix(path_or_stem);
    const std::string meta_path = stem + ".sigmf-meta";
    const std::string data_path = stem + ".sigmf-data";

    namespace fs = std::filesystem;
    const auto parent = fs::path(meta_path).parent_path();
    if (!parent.empty()) {
        std::error_code ec;
        fs::create_directories(parent, ec);
    }

    // 1. Write binary sample payload
    double ci16_scale = 1.0;
    {
        std::ofstream data_out(data_path, std::ios::binary | std::ios::trunc);
        if (!data_out) {
            return make_error(ErrorCode::StorageError, "Failed to open SigMF data file: " + data_path);
        }
        if (encoding == SampleEncoding::Cf32Le) {
            data_out.write(reinterpret_cast<const char*>(waveform.samples.data()),
                           static_cast<std::streamsize>(waveform.samples.size() * sizeof(ComplexF)));
        } else {
            const float peak = compute_peak_component(waveform.samples);
            ci16_scale = static_cast<double>(peak) / 32767.0;
            const float inv_scale = 32767.0f / peak;
            std::vector<std::int16_t> buf(waveform.samples.size() * 2);
            for (std::size_t i = 0; i < waveform.samples.size(); ++i) {
                buf[2 * i] = static_cast<std::int16_t>(
                    std::clamp(std::round(waveform.samples[i].real() * inv_scale), -32767.0f, 32767.0f));
                buf[2 * i + 1] = static_cast<std::int16_t>(
                    std::clamp(std::round(waveform.samples[i].imag() * inv_scale), -32767.0f, 32767.0f));
            }
            data_out.write(reinterpret_cast<const char*>(buf.data()),
                           static_cast<std::streamsize>(buf.size() * sizeof(std::int16_t)));
        }
        if (!data_out) {
            return make_error(ErrorCode::StorageError, "Failed writing SigMF data: " + data_path);
        }
    }

    // 2. Write SigMF v1.2 JSON metadata with Astrolabe extension fields & packet marker
    const std::size_t pkt_samples =
        waveform.packet_samples > 0 ? waveform.packet_samples : waveform.samples.size();
    std::ostringstream js;
    js << std::setprecision(12);
    js << "{\n"
       << "  \"global\": {\n"
       << "    \"core:datatype\": \""
       << (encoding == SampleEncoding::Cf32Le ? "cf32_le" : "ci16_le") << "\",\n"
       << "    \"core:sample_rate\": " << waveform.sample_rate_hz << ",\n"
       << "    \"core:version\": \"1.2.0\",\n"
       << "    \"core:description\": \"" << json_escape(waveform.description) << "\",\n"
       << "    \"astrolabe:standard\": \"" << json_escape(waveform.standard_name) << "\",\n"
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
    const std::string stem = strip_sigmf_suffix(path_or_stem);
    const std::string meta_path = stem + ".sigmf-meta";
    const std::string data_path = stem + ".sigmf-data";

    std::ifstream meta_in(meta_path);
    if (!meta_in) {
        return make_error(ErrorCode::StorageError, "Cannot open SigMF metadata: " + meta_path);
    }
    std::ostringstream ss;
    ss << meta_in.rdbuf();
    const std::string json = ss.str();

    const auto datatype = extract_json_string(json, "core:datatype");
    const auto srate = extract_json_number(json, "core:sample_rate");
    if (!datatype || !srate || *srate <= 0.0) {
        return make_error(ErrorCode::StorageError, "Invalid SigMF metadata fields in: " + meta_path);
    }

    IdealBasebandWaveform wf;
    wf.sample_rate_hz = *srate;
    wf.description = extract_json_string(json, "core:description").value_or("");
    wf.standard_name = extract_json_string(json, "astrolabe:standard").value_or("CUSTOM");
    wf.occupied_bw_hz = extract_json_number(json, "astrolabe:occupied_bw_hz").value_or(0.0);
    wf.papr_db = extract_json_number(json, "astrolabe:papr_db").value_or(0.0);
    wf.num_channels = static_cast<std::size_t>(
        extract_json_number(json, "astrolabe:num_channels").value_or(1.0));
    wf.packet_samples = static_cast<std::size_t>(
        extract_json_number(json, "astrolabe:packet_samples").value_or(0.0));
    wf.idle_samples = static_cast<std::size_t>(
        extract_json_number(json, "astrolabe:idle_samples").value_or(0.0));
    const double ci16_scale = extract_json_number(json, "astrolabe:ci16_scale").value_or(1.0 / 32767.0);

    std::ifstream data_in(data_path, std::ios::binary | std::ios::ate);
    if (!data_in) {
        return make_error(ErrorCode::StorageError, "Cannot open SigMF data file: " + data_path);
    }
    const auto file_size = static_cast<std::size_t>(data_in.tellg());
    data_in.seekg(0, std::ios::beg);

    if (*datatype == "cf32_le") {
        if (file_size % sizeof(ComplexF) != 0) {
            return make_error(ErrorCode::StorageError, "Corrupt cf32_le SigMF data length");
        }
        const std::size_t n = file_size / sizeof(ComplexF);
        wf.samples.resize(n);
        data_in.read(reinterpret_cast<char*>(wf.samples.data()),
                     static_cast<std::streamsize>(file_size));
    } else if (*datatype == "ci16_le") {
        if (file_size % (2 * sizeof(std::int16_t)) != 0) {
            return make_error(ErrorCode::StorageError, "Corrupt ci16_le SigMF data length");
        }
        const std::size_t n = file_size / (2 * sizeof(std::int16_t));
        std::vector<std::int16_t> raw(n * 2);
        data_in.read(reinterpret_cast<char*>(raw.data()), static_cast<std::streamsize>(file_size));
        wf.samples.resize(n);
        const float sc = static_cast<float>(ci16_scale);
        for (std::size_t i = 0; i < n; ++i) {
            wf.samples[i] = ComplexF(static_cast<float>(raw[2 * i]) * sc,
                                     static_cast<float>(raw[2 * i + 1]) * sc);
        }
    } else {
        return make_error(ErrorCode::NotSupported, "Unsupported SigMF datatype: " + *datatype);
    }

    if (wf.packet_samples == 0) {
        wf.packet_samples = wf.samples.size();
    }
    return wf;
}

Result<void> SigMfCodec::export_raw(const std::string& raw_path,
                                    const IdealBasebandWaveform& waveform,
                                    SampleEncoding encoding) {
    if (waveform.samples.empty()) {
        return make_error(ErrorCode::InvalidArgument, "Empty waveform");
    }
    std::ofstream out(raw_path, std::ios::binary | std::ios::trunc);
    if (!out) {
        return make_error(ErrorCode::StorageError, "Failed to open raw file: " + raw_path);
    }
    if (encoding == SampleEncoding::Cf32Le) {
        out.write(reinterpret_cast<const char*>(waveform.samples.data()),
                  static_cast<std::streamsize>(waveform.samples.size() * sizeof(ComplexF)));
    } else {
        const float inv_scale = 32767.0f / compute_peak_component(waveform.samples);
        std::vector<std::int16_t> buf(waveform.samples.size() * 2);
        for (std::size_t i = 0; i < waveform.samples.size(); ++i) {
            buf[2 * i] = static_cast<std::int16_t>(
                std::clamp(std::round(waveform.samples[i].real() * inv_scale), -32767.0f, 32767.0f));
            buf[2 * i + 1] = static_cast<std::int16_t>(
                std::clamp(std::round(waveform.samples[i].imag() * inv_scale), -32767.0f, 32767.0f));
        }
        out.write(reinterpret_cast<const char*>(buf.data()),
                  static_cast<std::streamsize>(buf.size() * sizeof(std::int16_t)));
    }
    return {};
}

Result<IdealBasebandWaveform> SigMfCodec::import_raw(const std::string& raw_path,
                                                     double sample_rate_hz,
                                                     SampleEncoding encoding) {
    if (sample_rate_hz <= 0.0) {
        return make_error(ErrorCode::InvalidArgument, "sample_rate_hz must be positive");
    }
    std::ifstream in(raw_path, std::ios::binary | std::ios::ate);
    if (!in) {
        return make_error(ErrorCode::StorageError, "Failed to open raw file: " + raw_path);
    }
    const auto sz = static_cast<std::size_t>(in.tellg());
    in.seekg(0, std::ios::beg);

    IdealBasebandWaveform wf;
    wf.standard_name = "RAW";
    wf.description = "Imported raw IQ";
    wf.sample_rate_hz = sample_rate_hz;

    if (encoding == SampleEncoding::Cf32Le) {
        const std::size_t n = sz / sizeof(ComplexF);
        wf.samples.resize(n);
        in.read(reinterpret_cast<char*>(wf.samples.data()),
                static_cast<std::streamsize>(n * sizeof(ComplexF)));
    } else {
        const std::size_t n = sz / (2 * sizeof(std::int16_t));
        std::vector<std::int16_t> raw(n * 2);
        in.read(reinterpret_cast<char*>(raw.data()),
                static_cast<std::streamsize>(n * 2 * sizeof(std::int16_t)));
        wf.samples.resize(n);
        constexpr float kScale = 1.0f / 32767.0f;
        for (std::size_t i = 0; i < n; ++i) {
            wf.samples[i] = ComplexF(static_cast<float>(raw[2 * i]) * kScale,
                                     static_cast<float>(raw[2 * i + 1]) * kScale);
        }
    }
    wf.packet_samples = wf.samples.size();
    return wf;
}

} // namespace astrolabe::waveform
