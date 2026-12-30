#include "sigmf_json.hpp"

#include <astrolabe/core/string_utils.hpp>

#include <cctype>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <locale>
#include <sstream>
#include <utility>

namespace astrolabe::waveform::detail {

std::string json_escape(const std::string& s) {
    static constexpr char kHex[] = "0123456789abcdef";
    std::string out;
    out.reserve(s.size() + 8);
    for (char c : s) {
        const auto uc = static_cast<unsigned char>(c);
        switch (c) {
        case '"': out += "\\\""; break;
        case '\\': out += "\\\\"; break;
        case '\b': out += "\\b"; break;
        case '\f': out += "\\f"; break;
        case '\n': out += "\\n"; break;
        case '\r': out += "\\r"; break;
        case '\t': out += "\\t"; break;
        default:
            if (uc < 0x20u) {
                out += "\\u00";
                out.push_back(kHex[(uc >> 4) & 0x0Fu]);
                out.push_back(kHex[uc & 0x0Fu]);
            } else {
                out.push_back(c);
            }
            break;
        }
    }
    return out;
}

namespace {

void append_utf8(std::string& out, std::uint32_t cp) {
    if (cp < 0x80u) {
        out.push_back(static_cast<char>(cp));
    } else if (cp < 0x800u) {
        out.push_back(static_cast<char>(0xC0u | (cp >> 6)));
        out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
    } else if (cp < 0x10000u) {
        out.push_back(static_cast<char>(0xE0u | (cp >> 12)));
        out.push_back(static_cast<char>(0x80u | ((cp >> 6) & 0x3Fu)));
        out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
    } else {
        out.push_back(static_cast<char>(0xF0u | (cp >> 18)));
        out.push_back(static_cast<char>(0x80u | ((cp >> 12) & 0x3Fu)));
        out.push_back(static_cast<char>(0x80u | ((cp >> 6) & 0x3Fu)));
        out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
    }
}

class MiniSigMfJsonParser {
public:
    explicit MiniSigMfJsonParser(std::string_view src) : src_(src) {}

    [[nodiscard]] bool parse_global(SigMfGlobalFields& out) {
        skip_ws();
        if (!consume('{')) return false;
        bool found_global = false;
        bool closed = false;
        skip_ws();
        if (peek() == '}') {
            ++pos_;
            return false;
        }
        while (pos_ < src_.size()) {
            skip_ws();
            std::string key;
            if (!parse_string(key)) return false;
            skip_ws();
            if (!consume(':')) return false;
            skip_ws();
            if (key == "global") {
                if (found_global || !parse_global_object(out)) return false;
                found_global = true;
            } else if (!skip_value(0)) {
                return false;
            }
            skip_ws();
            if (consume(',')) continue;
            if (consume('}')) {
                closed = true;
                break;
            }
            return false;
        }
        if (!closed || !found_global) return false;
        skip_ws();
        return pos_ == src_.size();
    }

private:
    static constexpr int kMaxDepth = 32;

    [[nodiscard]] char peek() const noexcept {
        return (pos_ < src_.size()) ? src_[pos_] : '\0';
    }

    void skip_ws() noexcept {
        while (pos_ < src_.size() && std::isspace(static_cast<unsigned char>(src_[pos_]))) {
            ++pos_;
        }
    }

    [[nodiscard]] bool consume(char ch) noexcept {
        if (pos_ < src_.size() && src_[pos_] == ch) {
            ++pos_;
            return true;
        }
        return false;
    }

    [[nodiscard]] bool parse_hex4(std::uint32_t& cp) noexcept {
        if (pos_ + 4 > src_.size()) return false;
        cp = 0;
        for (int i = 0; i < 4; ++i) {
            const char h = src_[pos_++];
            cp <<= 4;
            if (h >= '0' && h <= '9') cp |= static_cast<std::uint32_t>(h - '0');
            else if (h >= 'a' && h <= 'f') cp |= static_cast<std::uint32_t>(h - 'a' + 10);
            else if (h >= 'A' && h <= 'F') cp |= static_cast<std::uint32_t>(h - 'A' + 10);
            else return false;
        }
        return true;
    }

    [[nodiscard]] bool parse_unicode_escape(std::string& out) {
        std::uint32_t cp = 0;
        if (!parse_hex4(cp)) return false;
        if (cp >= 0xD800u && cp <= 0xDBFFu) {
            if (pos_ + 6 > src_.size() || src_[pos_] != '\\' || src_[pos_ + 1] != 'u') {
                return false;
            }
            pos_ += 2;
            std::uint32_t low = 0;
            if (!parse_hex4(low) || low < 0xDC00u || low > 0xDFFFu) return false;
            cp = 0x10000u + ((cp - 0xD800u) << 10) + (low - 0xDC00u);
        } else if (cp >= 0xDC00u && cp <= 0xDFFFu) {
            return false;
        }
        append_utf8(out, cp);
        return true;
    }

    [[nodiscard]] bool parse_escape(std::string& out) {
        if (pos_ >= src_.size()) return false;
        const char esc = src_[pos_++];
        switch (esc) {
        case '"': out.push_back('"'); return true;
        case '\\': out.push_back('\\'); return true;
        case '/': out.push_back('/'); return true;
        case 'b': out.push_back('\b'); return true;
        case 'f': out.push_back('\f'); return true;
        case 'n': out.push_back('\n'); return true;
        case 'r': out.push_back('\r'); return true;
        case 't': out.push_back('\t'); return true;
        case 'u': return parse_unicode_escape(out);
        default: return false;
        }
    }

    [[nodiscard]] bool parse_string(std::string& out) {
        if (!consume('"')) return false;
        out.clear();
        while (pos_ < src_.size()) {
            const char c = src_[pos_++];
            if (c == '"') return true;
            if (static_cast<unsigned char>(c) < 0x20u) return false;
            if (c == '\\') {
                if (!parse_escape(out)) return false;
            } else {
                out.push_back(c);
            }
        }
        return false;
    }

    [[nodiscard]] bool parse_number(double& out) {
        const std::size_t start = pos_;
        if (peek() == '-') ++pos_;
        if (pos_ >= src_.size() || !std::isdigit(static_cast<unsigned char>(src_[pos_]))) {
            return false;
        }
        while (pos_ < src_.size() && std::isdigit(static_cast<unsigned char>(src_[pos_]))) ++pos_;
        if (peek() == '.') {
            ++pos_;
            if (pos_ >= src_.size() || !std::isdigit(static_cast<unsigned char>(src_[pos_]))) {
                return false;
            }
            while (pos_ < src_.size() && std::isdigit(static_cast<unsigned char>(src_[pos_]))) {
                ++pos_;
            }
        }
        if (peek() == 'e' || peek() == 'E') {
            ++pos_;
            if (peek() == '+' || peek() == '-') ++pos_;
            if (pos_ >= src_.size() || !std::isdigit(static_cast<unsigned char>(src_[pos_]))) {
                return false;
            }
            while (pos_ < src_.size() && std::isdigit(static_cast<unsigned char>(src_[pos_]))) {
                ++pos_;
            }
        }
        auto parsed = parse_double(src_.substr(start, pos_ - start));
        if (!parsed) return false;
        out = *parsed;
        return true;
    }

    [[nodiscard]] bool skip_object(int depth) {
        ++pos_;
        skip_ws();
        if (consume('}')) return true;
        while (pos_ < src_.size()) {
            skip_ws();
            std::string k;
            if (!parse_string(k)) return false;
            skip_ws();
            if (!consume(':') || !skip_value(depth + 1)) return false;
            skip_ws();
            if (consume(',')) continue;
            return consume('}');
        }
        return false;
    }

    [[nodiscard]] bool skip_array(int depth) {
        ++pos_;
        skip_ws();
        if (consume(']')) return true;
        while (pos_ < src_.size()) {
            if (!skip_value(depth + 1)) return false;
            skip_ws();
            if (consume(',')) continue;
            return consume(']');
        }
        return false;
    }

    [[nodiscard]] bool skip_value(int depth) {
        if (depth > kMaxDepth) return false;
        skip_ws();
        switch (peek()) {
        case '"': {
            std::string tmp;
            return parse_string(tmp);
        }
        case '{': return skip_object(depth);
        case '[': return skip_array(depth);
        case 't':
            if (src_.substr(pos_, 4) == "true") { pos_ += 4; return true; }
            return false;
        case 'f':
            if (src_.substr(pos_, 5) == "false") { pos_ += 5; return true; }
            return false;
        case 'n':
            if (src_.substr(pos_, 4) == "null") { pos_ += 4; return true; }
            return false;
        default: {
            double num = 0.0;
            return parse_number(num);
        }
        }
    }

    [[nodiscard]] bool parse_global_object(SigMfGlobalFields& out) {
        if (!consume('{')) return false;
        skip_ws();
        if (consume('}')) return true;
        while (pos_ < src_.size()) {
            skip_ws();
            std::string key;
            if (!parse_string(key)) return false;
            skip_ws();
            if (!consume(':')) return false;
            skip_ws();
            const char c = peek();
            out.strings.erase(key);
            out.numbers.erase(key);
            if (c == '"') {
                std::string val;
                if (!parse_string(val)) return false;
                out.strings[std::move(key)] = std::move(val);
            } else if (c == '-' || std::isdigit(static_cast<unsigned char>(c))) {
                double val = 0.0;
                if (!parse_number(val)) return false;
                out.numbers[std::move(key)] = val;
            } else if (!skip_value(1)) {
                return false;
            }
            skip_ws();
            if (consume(',')) continue;
            return consume('}');
        }
        return false;
    }

    std::string_view src_;
    std::size_t pos_{0};
};

} // namespace

bool parse_sigmf_global_json(std::string_view src, SigMfGlobalFields& out) {
    MiniSigMfJsonParser parser(src);
    return parser.parse_global(out);
}

std::string format_sigmf_meta_json(const IdealBasebandWaveform& waveform,
                                   SampleEncoding encoding,
                                   std::size_t pkt_samples,
                                   double ci16_scale) {
    std::ostringstream js;
    js.imbue(std::locale::classic());
    js << std::setprecision(12);
    js << "{\n"
       << "  \"global\": {\n"
       << "    \"core:datatype\": \""
       << (encoding == SampleEncoding::Cf32Le ? "cf32_le" : "ci16_le") << "\",\n"
       << "    \"core:sample_rate\": " << waveform.sample_rate_hz << ",\n"
       << "    \"core:num_channels\": " << waveform.num_channels << ",\n"
       << "    \"core:version\": \"1.2.0\",\n"
       << "    \"core:description\": \"" << json_escape(waveform.description) << "\",\n"
       << "    \"astrolabe:standard\": \"" << json_escape(waveform.standard_name) << "\",\n"
       << "    \"astrolabe:occupied_bw_hz\": " << waveform.occupied_bw_hz << ",\n"
       << "    \"astrolabe:papr_db\": " << waveform.papr_db << ",\n"
       << "    \"astrolabe:num_channels\": " << waveform.num_channels << ",\n"
       << "    \"astrolabe:channel_layout\": \"interleaved\",\n"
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
    return js.str();
}

} // namespace astrolabe::waveform::detail
