#pragma once

namespace uhd {

class time_spec_t {
public:
    explicit time_spec_t(double secs = 0.0) noexcept : secs_(secs) {}
    [[nodiscard]] time_spec_t operator+(const time_spec_t& o) const noexcept {
        return time_spec_t(secs_ + o.secs_);
    }
    [[nodiscard]] double get_real_secs() const noexcept { return secs_; }

private:
    double secs_{0.0};
};

} // namespace uhd
