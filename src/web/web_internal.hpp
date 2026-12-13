#pragma once

#include <astrolabe/scpi/scpi_router.hpp>
#include <astrolabe/web/web_server.hpp>

#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace astrolabe::web::detail {

struct HttpRequest {
    using StringMap = std::map<std::string, std::string, std::less<>>;

    std::string method;
    std::string raw_target;
    std::string path;
    std::string http_version{"HTTP/1.1"};
    StringMap query;
    StringMap headers; // lowercased header names
    std::string body;

    [[nodiscard]] std::optional<std::string> header(std::string_view lower_name) const {
        const auto it = headers.find(lower_name);
        if (it == headers.end()) return std::nullopt;
        return it->second;
    }

    [[nodiscard]] std::optional<std::string> query_param(std::string_view name) const {
        const auto it = query.find(name);
        if (it == query.end()) return std::nullopt;
        return it->second;
    }
};

struct HttpResponse {
    int status{200};
    std::string status_text{"OK"};
    std::string content_type{"application/json; charset=utf-8"};
    std::vector<std::pair<std::string, std::string>> extra_headers;
    std::vector<std::uint8_t> body;

    [[nodiscard]] static HttpResponse json(int code, std::string_view text, std::string payload);
    [[nodiscard]] static HttpResponse error_json(int code,
                                                 std::string_view status_txt,
                                                 std::string_view err_code,
                                                 std::string_view message);
    [[nodiscard]] static HttpResponse binary(std::vector<std::uint8_t> payload);
    [[nodiscard]] static HttpResponse bytes(int code,
                                            std::string_view status_txt,
                                            std::string content_type,
                                            std::span<const std::uint8_t> data,
                                            std::string_view cache_control = "no-cache");
};

struct EmbeddedAsset {
    std::string_view content_type;
    std::span<const std::uint8_t> data;
};

// Provided by CMake-generated embedded_web_assets.cpp at build time.
[[nodiscard]] std::optional<EmbeddedAsset> find_embedded_web_asset(std::string_view path);

[[nodiscard]] std::string url_decode(std::string_view in);
[[nodiscard]] std::string url_decode_path(std::string_view in);
[[nodiscard]] std::vector<std::string> split_path_segments(std::string_view path);
[[nodiscard]] bool constant_time_equals(std::string_view a, std::string_view b) noexcept;

[[nodiscard]] bool is_strict_decimal_digits(std::string_view s) noexcept;
[[nodiscard]] std::string extract_host_without_port(std::string_view raw_host);
[[nodiscard]] bool parse_request_head(std::string_view head,
                                      HttpRequest& req,
                                      bool& duplicate_critical);
[[nodiscard]] bool is_allowed_host_and_origin(const WebServerOptions& opts, const HttpRequest& req);
[[nodiscard]] HttpResponse serve_static_asset(const WebServerOptions& opts,
                                              std::string_view req_path);
[[nodiscard]] bool send_http_response(std::intptr_t fd,
                                      const HttpResponse& resp,
                                      bool keep_alive,
                                      bool head_only) noexcept;

[[nodiscard]] HttpResponse handle_api_request(scpi::ScpiRouter& router,
                                              const WebServerOptions& opts,
                                              std::uint16_t bound_web_port,
                                              const HttpRequest& req);

} // namespace astrolabe::web::detail
