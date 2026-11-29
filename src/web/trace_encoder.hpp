#pragma once

#include <astrolabe/core/types.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace astrolabe::web {

// High-performance little-endian binary wire encoders for heavy RF visualization traces.
// Every endpoint stays strictly bounded in wire size (< 32 KB typical) regardless of raw IQ size,
// eliminating JSON serialization overhead and browser GC pauses.

// Format "ASPC" v1 (40-byte header + float32 min[bins] + float32 max[bins]):
//   Peak-preserving Min/Max decimation so narrowband CW spurs & mask spikes never disappear.
//   Supports server-side frequency zoom slicing via start_hz / stop_hz.
[[nodiscard]] std::vector<std::uint8_t> encode_spectrum_binary(
    const SpectrumTrace& trace,
    std::size_t max_bins = 2048,
    std::optional<double> start_hz_override = std::nullopt,
    std::optional<double> stop_hz_override = std::nullopt);

// Format "ATDM" v1 (48-byte header + float32 min[buckets] + avg[buckets] + max[buckets]):
//   Peak-preserving time-domain IQ burst envelope in dBm at the DUT reference plane.
[[nodiscard]] std::vector<std::uint8_t> encode_timedomain_binary(
    const TimeDomainEnvelope& env,
    std::size_t max_buckets = 1024);

// Format "ACNS" v1 (32-byte header + payload):
//   mode=0 (scatter): interleaved float32 (I, Q) stratified subsample capped at max_points.
//   mode=1 (density): sparse 2D persistence histogram {u16 gx, u16 gy, u32 count} on grid_size^2.
[[nodiscard]] std::vector<std::uint8_t> encode_constellation_binary(
    std::span<const ComplexF> points,
    bool density_mode,
    std::size_t grid_size = 256,
    std::size_t max_points = 4096);

} // namespace astrolabe::web
