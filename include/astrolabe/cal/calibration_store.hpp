#pragma once

#include <astrolabe/core/fixture_loss.hpp>
#include <astrolabe/core/types.hpp>

#include <cstdint>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace astrolabe {

// Hardware-agnostic calibration envelope stored in SQLite.
// Hardware backends serialize their own custom calibration model into payload_blob.
struct CalibrationRecord {
    std::uint64_t version{0};
    std::string backend_type;
    std::string device_serial;
    std::string model_type;
    std::string created_utc;
    bool is_active{false};
    std::string payload_format{"kv_v1"};
    std::string payload_blob;
};

class ICalibrationStore {
public:
    virtual ~ICalibrationStore() = default;

    // Atomically save a new calibration version and mark it active. Returns new version number.
    [[nodiscard]] virtual Result<std::uint64_t> save_and_activate(
        const std::string& backend_type,
        const std::string& device_serial,
        const std::string& model_type,
        const std::string& payload_format,
        const std::string& payload_blob) = 0;

    [[nodiscard]] virtual Result<std::optional<CalibrationRecord>> load_active(
        const std::string& backend_type,
        const std::string& device_serial) const = 0;

    [[nodiscard]] virtual Result<std::vector<std::uint64_t>> list_versions(
        const std::string& backend_type,
        const std::string& device_serial) const = 0;

    // List calibration version metadata (without payload_blob) newest-first.
    [[nodiscard]] virtual Result<std::vector<CalibrationRecord>> list_records(
        const std::string& backend_type,
        const std::string& device_serial) const {
        auto vers = list_versions(backend_type, device_serial);
        if (!vers) {
            return std::unexpected(vers.error());
        }
        std::vector<CalibrationRecord> out;
        out.reserve(vers->size());
        for (auto it = vers->rbegin(); it != vers->rend(); ++it) {
            CalibrationRecord rec;
            rec.version = *it;
            rec.backend_type = backend_type;
            rec.device_serial = device_serial;
            out.push_back(std::move(rec));
        }
        return out;
    }

    [[nodiscard]] virtual Result<CalibrationRecord> activate_version(
        const std::string& backend_type,
        const std::string& device_serial,
        std::uint64_t version) = 0;

    // External RF fixture / cable path loss (shared across any SDR hardware)
    [[nodiscard]] virtual Result<void> upsert_fixture_loss(const FixturePathLossPoint& pt) = 0;
    [[nodiscard]] virtual Result<void> upsert_fixture_losses(
        std::span<const FixturePathLossPoint> pts) = 0;
    [[nodiscard]] virtual Result<void> replace_fixture_losses(
        const std::string& port_id,
        const std::string& fixture_id,
        std::span<const FixturePathLossPoint> pts) = 0;
    [[nodiscard]] virtual Result<void> clear_fixture_losses(const std::string& port_id,
                                                            const std::string& fixture_id) = 0;
    [[nodiscard]] virtual Result<std::vector<FixturePathLossPoint>> load_fixture_losses(
        const std::string& port_id = "",
        const std::string& fixture_id = "") const = 0;
    [[nodiscard]] virtual Result<std::vector<std::string>> list_fixtures() const = 0;
    [[nodiscard]] virtual Result<void> set_active_fixture(const std::string& fixture_id) = 0;
    [[nodiscard]] virtual Result<std::string> get_active_fixture() const = 0;
};

class SqliteCalibrationStore final : public ICalibrationStore {
public:
    explicit SqliteCalibrationStore(const std::string& db_path);
    ~SqliteCalibrationStore() override;

    SqliteCalibrationStore(const SqliteCalibrationStore&) = delete;
    SqliteCalibrationStore& operator=(const SqliteCalibrationStore&) = delete;

    [[nodiscard]] Result<void> initialize();

    [[nodiscard]] Result<std::uint64_t> save_and_activate(const std::string& backend_type,
                                                          const std::string& device_serial,
                                                          const std::string& model_type,
                                                          const std::string& payload_format,
                                                          const std::string& payload_blob) override;

    [[nodiscard]] Result<std::optional<CalibrationRecord>> load_active(
        const std::string& backend_type,
        const std::string& device_serial) const override;

    [[nodiscard]] Result<std::vector<std::uint64_t>> list_versions(
        const std::string& backend_type,
        const std::string& device_serial) const override;

    [[nodiscard]] Result<std::vector<CalibrationRecord>> list_records(
        const std::string& backend_type,
        const std::string& device_serial) const override;

    [[nodiscard]] Result<CalibrationRecord> activate_version(const std::string& backend_type,
                                                             const std::string& device_serial,
                                                             std::uint64_t version) override;

    [[nodiscard]] Result<void> upsert_fixture_loss(const FixturePathLossPoint& pt) override;
    [[nodiscard]] Result<void> upsert_fixture_losses(
        std::span<const FixturePathLossPoint> pts) override;
    [[nodiscard]] Result<void> replace_fixture_losses(
        const std::string& port_id,
        const std::string& fixture_id,
        std::span<const FixturePathLossPoint> pts) override;
    [[nodiscard]] Result<void> clear_fixture_losses(const std::string& port_id,
                                                    const std::string& fixture_id) override;
    [[nodiscard]] Result<std::vector<FixturePathLossPoint>> load_fixture_losses(
        const std::string& port_id = "",
        const std::string& fixture_id = "") const override;
    [[nodiscard]] Result<std::vector<std::string>> list_fixtures() const override;
    [[nodiscard]] Result<void> set_active_fixture(const std::string& fixture_id) override;
    [[nodiscard]] Result<std::string> get_active_fixture() const override;

private:
    [[nodiscard]] Result<void> exec_sql_locked(const char* sql) const;
    [[nodiscard]] Result<std::optional<CalibrationRecord>> load_active_locked(
        const std::string& backend_type,
        const std::string& device_serial) const;

    mutable std::mutex db_mu_; // Guards db_handle_ and serializes SQLite transactions.
    std::string db_path_;      // Immutable after construction.
    void* db_handle_{nullptr}; // Opaque sqlite3*; guarded by db_mu_.
};

} // namespace astrolabe
