#pragma once

#include <astrolabe/waveform/sigmf.hpp>

#include <cstddef>
#include <span>
#include <string>
#include <vector>

namespace astrolabe::waveform::detail {

[[nodiscard]] bool all_samples_finite(std::span<const ComplexF> samples) noexcept;

[[nodiscard]] std::vector<ComplexF> interleave_channels(std::span<const ComplexF> planar,
                                                        std::size_t num_channels);

[[nodiscard]] std::vector<ComplexF> deinterleave_channels(std::span<const ComplexF> interleaved,
                                                          std::size_t num_channels);

[[nodiscard]] Result<double> write_iq_payload(const std::string& path,
                                              std::span<const ComplexF> samples,
                                              SampleEncoding encoding);

[[nodiscard]] Result<std::vector<ComplexF>> read_iq_payload(const std::string& path,
                                                            SampleEncoding encoding,
                                                            double ci16_scale);

[[nodiscard]] Result<std::string> read_meta_file(const std::string& meta_path);

} // namespace astrolabe::waveform::detail
