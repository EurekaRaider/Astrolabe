#include "sqlite_store_internal.hpp"

#include <astrolabe/cal/calibration_store.hpp>

#include <sqlite3.h>

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace astrolabe {

using cal_detail::bind_str;
using cal_detail::col_text;
using cal_detail::prepare_sql;
using cal_detail::require_db_locked;
using cal_detail::StmtGuard;
using cal_detail::TransactionGuard;

namespace {

constexpr int kSqliteBusyTimeoutMs = 3000;

constexpr const char* kCalibrationSchemaSql = R"SQL(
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

    CREATE TABLE IF NOT EXISTS host_settings (
        key   TEXT PRIMARY KEY,
        value TEXT NOT NULL
    );
)SQL";

[[nodiscard]] std::string current_utc_iso8601() {
    const auto now = std::chrono::system_clock::now();
    const std::time_t tt = std::chrono::system_clock::to_time_t(now);
    std::tm utc_tm{};
#ifdef _WIN32
    gmtime_s(&utc_tm, &tt);
#else
    gmtime_r(&tt, &utc_tm);
#endif
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%04d-%02d-%02dT%02d:%02d:%02dZ",
                  utc_tm.tm_year + 1900, utc_tm.tm_mon + 1, utc_tm.tm_mday,
                  utc_tm.tm_hour, utc_tm.tm_min, utc_tm.tm_sec);
    return std::string(buf);
}

[[nodiscard]] Result<std::uint64_t> query_next_version_locked(sqlite3* db,
                                                              const std::string& backend_type,
                                                              const std::string& device_serial) {
    StmtGuard sg;
    const char* q =
        "SELECT COALESCE(MAX(version), 0) FROM cal_records "
        "WHERE backend_type = ?1 AND device_serial = ?2;";
    if (auto r = prepare_sql(db, q, sg); !r) return std::unexpected(r.error());
    if (auto r = bind_str(db, sg.stmt, 1, backend_type); !r) return std::unexpected(r.error());
    if (auto r = bind_str(db, sg.stmt, 2, device_serial); !r) return std::unexpected(r.error());
    if (sqlite3_step(sg.stmt) != SQLITE_ROW) {
        return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
    }
    return static_cast<std::uint64_t>(sqlite3_column_int64(sg.stmt, 0)) + 1;
}

[[nodiscard]] Result<void> deactivate_records_locked(sqlite3* db,
                                                     const std::string& backend_type,
                                                     const std::string& device_serial,
                                                     bool active_only) {
    StmtGuard sg;
    const char* q = active_only
                        ? "UPDATE cal_records SET is_active = 0 "
                          "WHERE backend_type = ?1 AND device_serial = ?2 AND is_active = 1;"
                        : "UPDATE cal_records SET is_active = 0 "
                          "WHERE backend_type = ?1 AND device_serial = ?2;";
    if (auto r = prepare_sql(db, q, sg); !r) return r;
    if (auto r = bind_str(db, sg.stmt, 1, backend_type); !r) return r;
    if (auto r = bind_str(db, sg.stmt, 2, device_serial); !r) return r;
    if (sqlite3_step(sg.stmt) != SQLITE_DONE) {
        return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
    }
    return {};
}

[[nodiscard]] Result<void> insert_active_record_locked(sqlite3* db,
                                                       const std::string& backend_type,
                                                       const std::string& device_serial,
                                                       const std::string& model_type,
                                                       std::uint64_t version,
                                                       const std::string& created_utc,
                                                       const std::string& payload_format,
                                                       const std::string& payload_blob) {
    StmtGuard sg;
    const char* q =
        "INSERT INTO cal_records "
        "(backend_type, device_serial, model_type, version, created_utc, is_active, "
        " payload_format, payload_blob) "
        "VALUES (?1, ?2, ?3, ?4, ?5, 1, ?6, ?7);";
    if (auto r = prepare_sql(db, q, sg); !r) return r;
    if (auto r = bind_str(db, sg.stmt, 1, backend_type); !r) return r;
    if (auto r = bind_str(db, sg.stmt, 2, device_serial); !r) return r;
    if (auto r = bind_str(db, sg.stmt, 3, model_type); !r) return r;
    if (sqlite3_bind_int64(sg.stmt, 4, static_cast<sqlite3_int64>(version)) != SQLITE_OK) {
        return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
    }
    if (auto r = bind_str(db, sg.stmt, 5, created_utc); !r) return r;
    if (auto r = bind_str(db, sg.stmt, 6, payload_format); !r) return r;
    if (auto r = bind_str(db, sg.stmt, 7, payload_blob); !r) return r;
    if (sqlite3_step(sg.stmt) != SQLITE_DONE) {
        return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
    }
    return {};
}

[[nodiscard]] Result<void> set_version_active_locked(sqlite3* db,
                                                     const std::string& backend_type,
                                                     const std::string& device_serial,
                                                     std::uint64_t version) {
    StmtGuard sg;
    const char* q =
        "UPDATE cal_records SET is_active = 1 "
        "WHERE backend_type = ?1 AND device_serial = ?2 AND version = ?3;";
    if (auto r = prepare_sql(db, q, sg); !r) return r;
    if (auto r = bind_str(db, sg.stmt, 1, backend_type); !r) return r;
    if (auto r = bind_str(db, sg.stmt, 2, device_serial); !r) return r;
    if (sqlite3_bind_int64(sg.stmt, 3, static_cast<sqlite3_int64>(version)) != SQLITE_OK ||
        sqlite3_step(sg.stmt) != SQLITE_DONE) {
        return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
    }
    if (sqlite3_changes(db) == 0) {
        return make_error(ErrorCode::CalibrationError, "Requested calibration version not found");
    }
    return {};
}

[[nodiscard]] CalibrationRecord read_record_row(sqlite3_stmt* stmt, bool include_blob) {
    CalibrationRecord rec;
    rec.version = static_cast<std::uint64_t>(sqlite3_column_int64(stmt, 0));
    rec.backend_type = col_text(stmt, 1);
    rec.device_serial = col_text(stmt, 2);
    rec.model_type = col_text(stmt, 3);
    rec.created_utc = col_text(stmt, 4);
    rec.is_active = (sqlite3_column_int(stmt, 5) != 0);
    rec.payload_format = col_text(stmt, 6);
    if (include_blob) {
        rec.payload_blob = col_text(stmt, 7);
    }
    return rec;
}

} // namespace

SqliteCalibrationStore::SqliteCalibrationStore(const std::string& db_path) : db_path_(db_path) {}

SqliteCalibrationStore::~SqliteCalibrationStore() {
    std::lock_guard<std::mutex> lock(db_mu_);
    if (db_handle_) {
        sqlite3_close(static_cast<sqlite3*>(db_handle_));
        db_handle_ = nullptr;
    }
}

Result<void> SqliteCalibrationStore::exec_sql_locked(const char* sql) const {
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
    std::lock_guard<std::mutex> lock(db_mu_);
    if (db_handle_) {
        return {};
    }
    sqlite3* db = nullptr;
    const int rc = sqlite3_open_v2(
        db_path_.c_str(),
        &db,
        SQLITE_OPEN_READWRITE | SQLITE_OPEN_CREATE | SQLITE_OPEN_FULLMUTEX,
        nullptr);
    if (rc != SQLITE_OK) {
        std::string msg = db ? sqlite3_errmsg(db) : "Failed to open SQLite database";
        if (db) {
            sqlite3_close(db);
        }
        return make_error(ErrorCode::StorageError, msg);
    }
    db_handle_ = db;
    sqlite3_busy_timeout(db, kSqliteBusyTimeoutMs);

    if (auto r = exec_sql_locked("PRAGMA journal_mode=WAL; PRAGMA synchronous=NORMAL;"); !r) {
        sqlite3_close(db);
        db_handle_ = nullptr;
        return r;
    }
    if (auto r = exec_sql_locked(kCalibrationSchemaSql); !r) {
        sqlite3_close(db);
        db_handle_ = nullptr;
        return r;
    }
    return {};
}

Result<std::uint64_t> SqliteCalibrationStore::save_and_activate(
    const std::string& backend_type,
    const std::string& device_serial,
    const std::string& model_type,
    const std::string& payload_format,
    const std::string& payload_blob) {
    std::lock_guard<std::mutex> lock(db_mu_);
    auto db_res = require_db_locked(db_handle_);
    if (!db_res) return std::unexpected(db_res.error());
    sqlite3* db = *db_res;

    TransactionGuard tx(db);
    if (auto r = tx.begin(); !r) return std::unexpected(r.error());

    auto next_ver = query_next_version_locked(db, backend_type, device_serial);
    if (!next_ver) return std::unexpected(next_ver.error());

    if (auto r = deactivate_records_locked(db, backend_type, device_serial, true); !r) {
        return std::unexpected(r.error());
    }
    if (auto r = insert_active_record_locked(db, backend_type, device_serial, model_type,
                                             *next_ver, current_utc_iso8601(), payload_format,
                                             payload_blob);
        !r) {
        return std::unexpected(r.error());
    }
    if (auto r = tx.commit(); !r) return std::unexpected(r.error());
    return *next_ver;
}

Result<std::optional<CalibrationRecord>> SqliteCalibrationStore::load_active_locked(
    const std::string& backend_type,
    const std::string& device_serial) const {
    auto db_res = require_db_locked(db_handle_);
    if (!db_res) return std::unexpected(db_res.error());
    sqlite3* db = *db_res;

    StmtGuard sg;
    const char* q =
        "SELECT version, backend_type, device_serial, model_type, created_utc, "
        "       is_active, payload_format, payload_blob "
        "FROM cal_records "
        "WHERE backend_type = ?1 AND device_serial = ?2 AND is_active = 1 "
        "ORDER BY version DESC LIMIT 1;";
    if (auto r = prepare_sql(db, q, sg); !r) return std::unexpected(r.error());
    if (auto r = bind_str(db, sg.stmt, 1, backend_type); !r) return std::unexpected(r.error());
    if (auto r = bind_str(db, sg.stmt, 2, device_serial); !r) return std::unexpected(r.error());

    const int rc = sqlite3_step(sg.stmt);
    if (rc == SQLITE_DONE) {
        return std::optional<CalibrationRecord>{std::nullopt};
    }
    if (rc != SQLITE_ROW) {
        return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
    }
    return read_record_row(sg.stmt, true);
}

Result<std::optional<CalibrationRecord>> SqliteCalibrationStore::load_active(
    const std::string& backend_type,
    const std::string& device_serial) const {
    std::lock_guard<std::mutex> lock(db_mu_);
    return load_active_locked(backend_type, device_serial);
}

Result<std::vector<std::uint64_t>> SqliteCalibrationStore::list_versions(
    const std::string& backend_type,
    const std::string& device_serial) const {
    std::lock_guard<std::mutex> lock(db_mu_);
    auto db_res = require_db_locked(db_handle_);
    if (!db_res) return std::unexpected(db_res.error());
    sqlite3* db = *db_res;

    StmtGuard sg;
    const char* q =
        "SELECT version FROM cal_records "
        "WHERE backend_type = ?1 AND device_serial = ?2 ORDER BY version ASC;";
    if (auto r = prepare_sql(db, q, sg); !r) return std::unexpected(r.error());
    if (auto r = bind_str(db, sg.stmt, 1, backend_type); !r) return std::unexpected(r.error());
    if (auto r = bind_str(db, sg.stmt, 2, device_serial); !r) return std::unexpected(r.error());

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

Result<std::vector<CalibrationRecord>> SqliteCalibrationStore::list_records(
    const std::string& backend_type,
    const std::string& device_serial) const {
    std::lock_guard<std::mutex> lock(db_mu_);
    auto db_res = require_db_locked(db_handle_);
    if (!db_res) return std::unexpected(db_res.error());
    sqlite3* db = *db_res;

    StmtGuard sg;
    const char* q =
        "SELECT version, backend_type, device_serial, model_type, created_utc, "
        "       is_active, payload_format "
        "FROM cal_records "
        "WHERE backend_type = ?1 AND device_serial = ?2 ORDER BY version DESC;";
    if (auto r = prepare_sql(db, q, sg); !r) return std::unexpected(r.error());
    if (auto r = bind_str(db, sg.stmt, 1, backend_type); !r) return std::unexpected(r.error());
    if (auto r = bind_str(db, sg.stmt, 2, device_serial); !r) return std::unexpected(r.error());

    std::vector<CalibrationRecord> records;
    while (true) {
        const int rc = sqlite3_step(sg.stmt);
        if (rc == SQLITE_ROW) {
            records.push_back(read_record_row(sg.stmt, false));
        } else if (rc == SQLITE_DONE) {
            break;
        } else {
            return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
        }
    }
    return records;
}

Result<CalibrationRecord> SqliteCalibrationStore::activate_version(
    const std::string& backend_type,
    const std::string& device_serial,
    std::uint64_t version) {
    std::lock_guard<std::mutex> lock(db_mu_);
    auto db_res = require_db_locked(db_handle_);
    if (!db_res) return std::unexpected(db_res.error());
    sqlite3* db = *db_res;

    TransactionGuard tx(db);
    if (auto r = tx.begin(); !r) return std::unexpected(r.error());
    if (auto r = deactivate_records_locked(db, backend_type, device_serial, false); !r) {
        return std::unexpected(r.error());
    }
    if (auto r = set_version_active_locked(db, backend_type, device_serial, version); !r) {
        return std::unexpected(r.error());
    }
    if (auto r = tx.commit(); !r) return std::unexpected(r.error());

    auto active = load_active_locked(backend_type, device_serial);
    if (!active) return std::unexpected(active.error());
    if (!active->has_value()) {
        return make_error(ErrorCode::CalibrationError, "Failed to reload activated version");
    }
    return **active;
}

} // namespace astrolabe
