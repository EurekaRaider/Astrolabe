#pragma once

#include <astrolabe/core/types.hpp>

#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <string>
#include <string_view>

namespace astrolabe {

enum class ScpiParamArity : std::uint8_t {
    Single = 1,
    PairCsv = 2,
};

// Declarative SCPI sub-header to ParameterMap mapping rule.
// Eliminates procedural if-else chains while keeping astrolabe_scpi 100% decoupled from
// concrete communication standard modules.
//
// Pattern syntax (colon-separated sub-nodes after <STD>:):
//   - Standard SCPI-1999 short/long mnemonics: UPPERCASE = required short form,
//     lowercase = optional long suffix (e.g. "PRESet" matches "PRES" or "PRESET").
//   - Indexed carrier wildcard "CC#" matches "CC0".."CC7" and substitutes the digit
//     into '#' placeholders inside `key_first` and `key_second`.
struct ScpiParamRule {
    std::string_view pattern;
    std::string_view key_first;
    std::string_view key_second{};
    std::string_view default_first{};
    std::string_view default_second{};
    ScpiParamArity arity{ScpiParamArity::Single};
};

// Returns true if `subnodes` (header nodes after <STD>) match any rule in `rules`.
// Safe to call on read-only query checks without mutating state.
[[nodiscard]] bool matches_scpi_param_rule(std::span<const ScpiParamRule> rules,
                                           std::span<const std::string> subnodes) noexcept;

using ScpiParamMergeFn =
    std::function<void(ParameterMap& params, std::string_view key, std::string_view value)>;

// Execute a table-driven set or query against `params`.
// Returns Result<true> when matched and applied/queried, Result<false> when no rule matched,
// or an Error when arguments for a matched rule are missing/malformed.
[[nodiscard]] Result<bool> apply_scpi_param_rules(std::span<const ScpiParamRule> rules,
                                                  std::span<const std::string> subnodes,
                                                  std::span<const std::string> args,
                                                  bool is_query,
                                                  ParameterMap& params,
                                                  std::optional<std::string>& query_out,
                                                  const ScpiParamMergeFn& merge_fn = {});

// Standard-agnostic single-entry & batch parameter merging (trims whitespace, lowercases keys).
void merge_plain_param_entry(ParameterMap& params,
                             std::string_view key,
                             std::string_view value);
void merge_plain_param_map(ParameterMap& dst, const ParameterMap& incoming);

// Merge a single 3GPP/CA-aware standard parameter key/value while keeping 1CC unprefixed keys and
// `cc0.*` / `cc1.*` carrier-prefixed keys mutually consistent across `1CC <-> 2CC` and preset transitions.
void merge_standard_param_entry(ParameterMap& params,
                                std::string_view key,
                                std::string_view value);

// Merge a batch ParameterMap (e.g. from JSON API) applying `ca` and `preset` mode transitions
// before per-field overrides so alphabetical map iteration order never clobbers explicit fields.
void merge_standard_param_map(ParameterMap& dst, const ParameterMap& incoming);

} // namespace astrolabe
