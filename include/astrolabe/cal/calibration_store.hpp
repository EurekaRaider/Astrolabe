#pragma once

#include <astrolabe/core/types.hpp>

#include <cstdint>
#include <optional>
#include <string>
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

    [[nodiscard]] virtual Result<CalibrationRecord> activate_version(
        const std::string& backend_type,
        const std::string& device_serial,
        std::uint64_t version) = 0;

    // External RF fixture / cable path loss (shared across any SDR hardware)
    virtual Result<void> upsert_fixture_loss(const FixturePathLossPoint& pt) = 0;
    virtual Result<void> clear_fixture_losses(const std::string& port_id,
                                              const std::string& fixture_id) = 0;
    [[nodiscard]] virtual Result<std::vector<FixturePathLossPoint>> load_fixture_losses(
        const std::string& port_id = "",
        const std::string& fixture_id = "") const = 0;
};

class SqliteCalibrationStore final : public ICalibrationStore {
public:
    explicit SqliteCalibrationStore(const std::string& db_path);
    ~SqliteCalibrationStore() override;

    SqliteCalibrationStore(const SqliteCalibrationStore&) = delete;
    SqliteCalibrationStore& operator=(const SqliteCalibrationStore&) = delete;

    [[nodiscard]] Result<void> initialize();

    Result<std::uint64_t> save_and_activate(const std::string& backend_type,
                                            const std::string& device_serial,
                                            const std::string& model_type,
                                            const std::string& payload_format,
                                            const std::string& payload_blob) override;

    Result<std::optional<CalibrationRecord>> load_active(
        const std::string& backend_type,
        const std::string& device_serial) const override;

    Result<std::vector<std::uint64_t>> list_versions(
        const std::string& backend_type,
        const std::string& device_serial) const override;

    Result<CalibrationRecord> activate_version(const std::string& backend_type,
                                               const std::string& device_serial,
                                               std::uint64_t version) override;

    Result<void> upsert_fixture_loss(const FixturePathLossPoint& pt) override;
    Result<void> clear_fixture_losses(const std::string& port_id,
                                      const std::string& fixture_id) override;
    Result<std::vector<FixturePathLossPoint>> load_fixture_losses(
        const std::string& port_id = "",
        const std::string& fixture_id = "") const override;

private:
    Result<void> exec_sql(const char* sql) const;

    std::string db_path_;
    void* db_handle_{nullptr}; // sqlite3* kept opaque in header
};

} // namespace astrolabe
