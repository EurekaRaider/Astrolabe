#include <astrolabe/cal/calibration_store.hpp>

#include <sqlite3.h>

#include <chrono>
#include <ctime>
#include <iomanip>
#include <sstream>

namespace astrolabe {

namespace {

std::string current_utc_iso8601() {
    const auto now = std::chrono::system_clock::now();
    const std::time_t tt = std::chrono::system_clock::to_time_t(now);
    std::tm utc_tm{};
#ifdef _WIN32
    gmtime_s(&utc_tm, &tt);
#else
    gmtime_r(&tt, &utc_tm);
#endif
    std::ostringstream oss;
    oss << std::put_time(&utc_tm, "%Y-%m-%dT%H:%M:%SZ");
    return oss.str();
}

struct StmtGuard {
    sqlite3_stmt* stmt{nullptr};
    ~StmtGuard() {
        if (stmt) {
            sqlite3_finalize(stmt);
        }
    }
};

std::string col_text(sqlite3_stmt* stmt, int idx) {
    const unsigned char* txt = sqlite3_column_text(stmt, idx);
    return txt ? reinterpret_cast<const char*>(txt) : "";
}

} // namespace

SqliteCalibrationStore::SqliteCalibrationStore(const std::string& db_path) : db_path_(db_path) {}

SqliteCalibrationStore::~SqliteCalibrationStore() {
    if (db_handle_) {
        sqlite3_close(static_cast<sqlite3*>(db_handle_));
        db_handle_ = nullptr;
    }
}

Result<void> SqliteCalibrationStore::exec_sql(const char* sql) const {
    auto* db = static_cast<sqlite3*>(db_handle_);
    char* err_msg = nullptr;
    const int rc = sqlite3_exec(db, sql, nullptr, nullptr, &err_msg);
    if (rc != SQLITE_OK) {
        std::string msg = err_msg ? err_msg : sqlite3_errmsg(db);
        if (err_msg) {
            sqlite3_free(err_msg);
        }
        return make_error(ErrorCode::StorageError, "SQLite error: " + msg);
    }
    return {};
}

Result<void> SqliteCalibrationStore::initialize() {
    sqlite3* db = nullptr;
    const int rc = sqlite3_open(db_path_.c_str(), &db);
    if (rc != SQLITE_OK) {
        std::string msg = db ? sqlite3_errmsg(db) : "Failed to open SQLite database";
        if (db) {
            sqlite3_close(db);
        }
        return make_error(ErrorCode::StorageError, msg);
    }
    db_handle_ = db;
    sqlite3_busy_timeout(db, 3000);

    if (auto r = exec_sql("PRAGMA journal_mode=WAL; PRAGMA synchronous=NORMAL;"); !r) {
        return r;
    }

    const char* schema_sql = R"SQL(
        CREATE TABLE IF NOT EXISTS cal_records (
            record_id      INTEGER PRIMARY KEY AUTOINCREMENT,
            backend_type   TEXT NOT NULL,
            device_serial  TEXT NOT NULL,
            model_type     TEXT NOT NULL,
            version        INTEGER NOT NULL,
            created_utc    TEXT NOT NULL,
            is_active      INTEGER NOT NULL DEFAULT 0,
            payload_format TEXT NOT NULL,
            payload_blob   TEXT NOT NULL,
            UNIQUE(backend_type, device_serial, version)
        );
        CREATE INDEX IF NOT EXISTS idx_cal_active
            ON cal_records(backend_type, device_serial, is_active);

        CREATE TABLE IF NOT EXISTS fixture_path_loss (
            port_id    TEXT NOT NULL,
            fixture_id TEXT NOT NULL,
            freq_hz    REAL NOT NULL,
            loss_db    REAL NOT NULL,
            PRIMARY KEY(port_id, fixture_id, freq_hz)
        );
    )SQL";

    return exec_sql(schema_sql);
}

Result<std::uint64_t> SqliteCalibrationStore::save_and_activate(
    const std::string& backend_type,
    const std::string& device_serial,
    const std::string& model_type,
    const std::string& payload_format,
    const std::string& payload_blob) {
    auto* db = static_cast<sqlite3*>(db_handle_);
    if (!db) {
        return make_error(ErrorCode::StorageError, "Calibration store not initialized");
    }

    if (auto r = exec_sql("BEGIN IMMEDIATE TRANSACTION;"); !r) {
        return std::unexpected(r.error());
    }

    std::uint64_t next_version = 1;
    {
        StmtGuard sg;
        const char* q =
            "SELECT COALESCE(MAX(version), 0) FROM cal_records "
            "WHERE backend_type = ?1 AND device_serial = ?2;";
        if (sqlite3_prepare_v2(db, q, -1, &sg.stmt, nullptr) != SQLITE_OK) {
            (void)exec_sql("ROLLBACK;");
            return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
        }
        sqlite3_bind_text(sg.stmt, 1, backend_type.c_str(), -1, SQLITE_TRANSIENT);
        sqlite3_bind_text(sg.stmt, 2, device_serial.c_str(), -1, SQLITE_TRANSIENT);
        if (sqlite3_step(sg.stmt) == SQLITE_ROW) {
            next_version = static_cast<std::uint64_t>(sqlite3_column_int64(sg.stmt, 0)) + 1;
        }
    }

    {
        StmtGuard sg;
        const char* q =
            "UPDATE cal_records SET is_active = 0 "
            "WHERE backend_type = ?1 AND device_serial = ?2 AND is_active = 1;";
        if (sqlite3_prepare_v2(db, q, -1, &sg.stmt, nullptr) != SQLITE_OK) {
            (void)exec_sql("ROLLBACK;");
            return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
        }
        sqlite3_bind_text(sg.stmt, 1, backend_type.c_str(), -1, SQLITE_TRANSIENT);
        sqlite3_bind_text(sg.stmt, 2, device_serial.c_str(), -1, SQLITE_TRANSIENT);
        if (sqlite3_step(sg.stmt) != SQLITE_DONE) {
            (void)exec_sql("ROLLBACK;");
            return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
        }
    }

    const std::string ts = current_utc_iso8601();
    {
        StmtGuard sg;
        const char* q =
            "INSERT INTO cal_records "
            "(backend_type, device_serial, model_type, version, created_utc, is_active, "
            " payload_format, payload_blob) "
            "VALUES (?1, ?2, ?3, ?4, ?5, 1, ?6, ?7);";
        if (sqlite3_prepare_v2(db, q, -1, &sg.stmt, nullptr) != SQLITE_OK) {
            (void)exec_sql("ROLLBACK;");
            return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
        }
        sqlite3_bind_text(sg.stmt, 1, backend_type.c_str(), -1, SQLITE_TRANSIENT);
        sqlite3_bind_text(sg.stmt, 2, device_serial.c_str(), -1, SQLITE_TRANSIENT);
        sqlite3_bind_text(sg.stmt, 3, model_type.c_str(), -1, SQLITE_TRANSIENT);
        sqlite3_bind_int64(sg.stmt, 4, static_cast<sqlite3_int64>(next_version));
        sqlite3_bind_text(sg.stmt, 5, ts.c_str(), -1, SQLITE_TRANSIENT);
        sqlite3_bind_text(sg.stmt, 6, payload_format.c_str(), -1, SQLITE_TRANSIENT);
        sqlite3_bind_text(sg.stmt, 7, payload_blob.c_str(),
                          static_cast<int>(payload_blob.size()), SQLITE_TRANSIENT);
        if (sqlite3_step(sg.stmt) != SQLITE_DONE) {
            (void)exec_sql("ROLLBACK;");
            return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
        }
    }

    if (auto r = exec_sql("COMMIT;"); !r) {
        (void)exec_sql("ROLLBACK;");
        return std::unexpected(r.error());
    }
    return next_version;
}

Result<std::optional<CalibrationRecord>> SqliteCalibrationStore::load_active(
    const std::string& backend_type,
    const std::string& device_serial) const {
    auto* db = static_cast<sqlite3*>(db_handle_);
    if (!db) {
        return make_error(ErrorCode::StorageError, "Calibration store not initialized");
    }

    StmtGuard sg;
    const char* q =
        "SELECT version, backend_type, device_serial, model_type, created_utc, "
        "       is_active, payload_format, payload_blob "
        "FROM cal_records "
        "WHERE backend_type = ?1 AND device_serial = ?2 AND is_active = 1 "
        "ORDER BY version DESC LIMIT 1;";
    if (sqlite3_prepare_v2(db, q, -1, &sg.stmt, nullptr) != SQLITE_OK) {
        return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
    }
    sqlite3_bind_text(sg.stmt, 1, backend_type.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(sg.stmt, 2, device_serial.c_str(), -1, SQLITE_TRANSIENT);

    const int rc = sqlite3_step(sg.stmt);
    if (rc == SQLITE_DONE) {
        return std::optional<CalibrationRecord>{std::nullopt};
    }
    if (rc != SQLITE_ROW) {
        return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
    }

    CalibrationRecord rec;
    rec.version = static_cast<std::uint64_t>(sqlite3_column_int64(sg.stmt, 0));
    rec.backend_type = col_text(sg.stmt, 1);
    rec.device_serial = col_text(sg.stmt, 2);
    rec.model_type = col_text(sg.stmt, 3);
    rec.created_utc = col_text(sg.stmt, 4);
    rec.is_active = (sqlite3_column_int(sg.stmt, 5) != 0);
    rec.payload_format = col_text(sg.stmt, 6);
    rec.payload_blob = col_text(sg.stmt, 7);
    return rec;
}

Result<std::vector<std::uint64_t>> SqliteCalibrationStore::list_versions(
    const std::string& backend_type,
    const std::string& device_serial) const {
    auto* db = static_cast<sqlite3*>(db_handle_);
    if (!db) {
        return make_error(ErrorCode::StorageError, "Calibration store not initialized");
    }

    StmtGuard sg;
    const char* q =
        "SELECT version FROM cal_records "
        "WHERE backend_type = ?1 AND device_serial = ?2 ORDER BY version ASC;";
    if (sqlite3_prepare_v2(db, q, -1, &sg.stmt, nullptr) != SQLITE_OK) {
        return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
    }
    sqlite3_bind_text(sg.stmt, 1, backend_type.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(sg.stmt, 2, device_serial.c_str(), -1, SQLITE_TRANSIENT);

    std::vector<std::uint64_t> versions;
    while (true) {
        const int rc = sqlite3_step(sg.stmt);
        if (rc == SQLITE_ROW) {
            versions.push_back(static_cast<std::uint64_t>(sqlite3_column_int64(sg.stmt, 0)));
        } else if (rc == SQLITE_DONE) {
            break;
        } else {
            return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
        }
    }
    return versions;
}

Result<CalibrationRecord> SqliteCalibrationStore::activate_version(
    const std::string& backend_type,
    const std::string& device_serial,
    std::uint64_t version) {
    auto* db = static_cast<sqlite3*>(db_handle_);
    if (!db) {
        return make_error(ErrorCode::StorageError, "Calibration store not initialized");
    }

    if (auto r = exec_sql("BEGIN IMMEDIATE TRANSACTION;"); !r) {
        return std::unexpected(r.error());
    }

    {
        StmtGuard sg;
        const char* q =
            "UPDATE cal_records SET is_active = 0 "
            "WHERE backend_type = ?1 AND device_serial = ?2;";
        if (sqlite3_prepare_v2(db, q, -1, &sg.stmt, nullptr) != SQLITE_OK) {
            (void)exec_sql("ROLLBACK;");
            return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
        }
        sqlite3_bind_text(sg.stmt, 1, backend_type.c_str(), -1, SQLITE_TRANSIENT);
        sqlite3_bind_text(sg.stmt, 2, device_serial.c_str(), -1, SQLITE_TRANSIENT);
        if (sqlite3_step(sg.stmt) != SQLITE_DONE) {
            (void)exec_sql("ROLLBACK;");
            return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
        }
    }

    {
        StmtGuard sg;
        const char* q =
            "UPDATE cal_records SET is_active = 1 "
            "WHERE backend_type = ?1 AND device_serial = ?2 AND version = ?3;";
        if (sqlite3_prepare_v2(db, q, -1, &sg.stmt, nullptr) != SQLITE_OK) {
            (void)exec_sql("ROLLBACK;");
            return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
        }
        sqlite3_bind_text(sg.stmt, 1, backend_type.c_str(), -1, SQLITE_TRANSIENT);
        sqlite3_bind_text(sg.stmt, 2, device_serial.c_str(), -1, SQLITE_TRANSIENT);
        sqlite3_bind_int64(sg.stmt, 3, static_cast<sqlite3_int64>(version));
        if (sqlite3_step(sg.stmt) != SQLITE_DONE) {
            (void)exec_sql("ROLLBACK;");
            return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
        }
        if (sqlite3_changes(db) == 0) {
            (void)exec_sql("ROLLBACK;");
            return make_error(ErrorCode::CalibrationError, "Requested calibration version not found");
        }
    }

    if (auto r = exec_sql("COMMIT;"); !r) {
        (void)exec_sql("ROLLBACK;");
        return std::unexpected(r.error());
    }

    auto active = load_active(backend_type, device_serial);
    if (!active) {
        return std::unexpected(active.error());
    }
    if (!active->has_value()) {
        return make_error(ErrorCode::CalibrationError, "Failed to reload activated version");
    }
    return **active;
}

Result<void> SqliteCalibrationStore::upsert_fixture_loss(const FixturePathLossPoint& pt) {
    auto* db = static_cast<sqlite3*>(db_handle_);
    if (!db) {
        return make_error(ErrorCode::StorageError, "Calibration store not initialized");
    }

    StmtGuard sg;
    const char* q =
        "INSERT INTO fixture_path_loss (port_id, fixture_id, freq_hz, loss_db) "
        "VALUES (?1, ?2, ?3, ?4) "
        "ON CONFLICT(port_id, fixture_id, freq_hz) DO UPDATE SET loss_db = excluded.loss_db;";
    if (sqlite3_prepare_v2(db, q, -1, &sg.stmt, nullptr) != SQLITE_OK) {
        return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
    }
    sqlite3_bind_text(sg.stmt, 1, pt.port_id.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(sg.stmt, 2, pt.fixture_id.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_double(sg.stmt, 3, pt.freq_hz);
    sqlite3_bind_double(sg.stmt, 4, pt.loss_db);

    if (sqlite3_step(sg.stmt) != SQLITE_DONE) {
        return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
    }
    return {};
}

Result<void> SqliteCalibrationStore::clear_fixture_losses(const std::string& port_id,
                                                          const std::string& fixture_id) {
    auto* db = static_cast<sqlite3*>(db_handle_);
    if (!db) {
        return make_error(ErrorCode::StorageError, "Calibration store not initialized");
    }
    StmtGuard sg;
    const char* q =
        "DELETE FROM fixture_path_loss "
        "WHERE (?1 = '' OR port_id = ?1) AND (?2 = '' OR fixture_id = ?2);";
    if (sqlite3_prepare_v2(db, q, -1, &sg.stmt, nullptr) != SQLITE_OK) {
        return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
    }
    sqlite3_bind_text(sg.stmt, 1, port_id.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(sg.stmt, 2, fixture_id.c_str(), -1, SQLITE_TRANSIENT);
    if (sqlite3_step(sg.stmt) != SQLITE_DONE) {
        return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
    }
    return {};
}

Result<std::vector<FixturePathLossPoint>> SqliteCalibrationStore::load_fixture_losses(
    const std::string& port_id,
    const std::string& fixture_id) const {
    auto* db = static_cast<sqlite3*>(db_handle_);
    if (!db) {
        return make_error(ErrorCode::StorageError, "Calibration store not initialized");
    }
    StmtGuard sg;
    const char* q =
        "SELECT port_id, fixture_id, freq_hz, loss_db FROM fixture_path_loss "
        "WHERE (?1 = '' OR port_id = ?1) AND (?2 = '' OR fixture_id = ?2) "
        "ORDER BY port_id ASC, freq_hz ASC;";
    if (sqlite3_prepare_v2(db, q, -1, &sg.stmt, nullptr) != SQLITE_OK) {
        return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
    }
    sqlite3_bind_text(sg.stmt, 1, port_id.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(sg.stmt, 2, fixture_id.c_str(), -1, SQLITE_TRANSIENT);

    std::vector<FixturePathLossPoint> out;
    while (true) {
        const int rc = sqlite3_step(sg.stmt);
        if (rc == SQLITE_ROW) {
            FixturePathLossPoint pt;
            pt.port_id = col_text(sg.stmt, 0);
            pt.fixture_id = col_text(sg.stmt, 1);
            pt.freq_hz = sqlite3_column_double(sg.stmt, 2);
            pt.loss_db = sqlite3_column_double(sg.stmt, 3);
            out.push_back(std::move(pt));
        } else if (rc == SQLITE_DONE) {
            break;
        } else {
            return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
        }
    }
    return out;
}

} // namespace astrolabe
