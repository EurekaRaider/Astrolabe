#include "sqlite_store_internal.hpp"

#include <astrolabe/cal/calibration_store.hpp>

#include <sqlite3.h>

#include <cmath>
#include <utility>

namespace astrolabe {

using cal_detail::bind_str;
using cal_detail::col_text;
using cal_detail::StmtGuard;
using cal_detail::TransactionGuard;

namespace {

[[nodiscard]] Result<void> validate_fixture_point(const FixturePathLossPoint& pt) {
    if (!std::isfinite(pt.freq_hz) || pt.freq_hz < 0.0 || !std::isfinite(pt.loss_db)) {
        return make_error(ErrorCode::InvalidArgument,
                          "Fixture path loss point requires finite freq_hz >= 0 and finite loss_db");
    }
    return {};
}

[[nodiscard]] Result<void> insert_fixture_points_locked(sqlite3* db,
                                                        std::span<const FixturePathLossPoint> pts) {
    StmtGuard sg;
    const char* q =
        "INSERT INTO fixture_path_loss (port_id, fixture_id, freq_hz, loss_db) "
        "VALUES (?1, ?2, ?3, ?4) "
        "ON CONFLICT(port_id, fixture_id, freq_hz) DO UPDATE SET loss_db = excluded.loss_db;";
    if (sqlite3_prepare_v2(db, q, -1, &sg.stmt, nullptr) != SQLITE_OK) {
        return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
    }
    for (const auto& pt : pts) {
        sqlite3_reset(sg.stmt);
        sqlite3_clear_bindings(sg.stmt);
        if (auto r = bind_str(db, sg.stmt, 1, pt.port_id); !r) return r;
        if (auto r = bind_str(db, sg.stmt, 2, pt.fixture_id); !r) return r;
        if (sqlite3_bind_double(sg.stmt, 3, pt.freq_hz) != SQLITE_OK ||
            sqlite3_bind_double(sg.stmt, 4, pt.loss_db) != SQLITE_OK ||
            sqlite3_step(sg.stmt) != SQLITE_DONE) {
            return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
        }
    }
    return {};
}

} // namespace

Result<void> SqliteCalibrationStore::upsert_fixture_loss(const FixturePathLossPoint& pt) {
    return upsert_fixture_losses(std::span<const FixturePathLossPoint>(&pt, 1));
}

Result<void> SqliteCalibrationStore::upsert_fixture_losses(
    std::span<const FixturePathLossPoint> pts) {
    for (const auto& pt : pts) {
        if (auto r = validate_fixture_point(pt); !r) {
            return r;
        }
    }
    std::lock_guard<std::mutex> lock(db_mu_);
    auto* db = static_cast<sqlite3*>(db_handle_);
    if (!db) {
        return make_error(ErrorCode::StorageError, "Calibration store not initialized");
    }
    if (pts.empty()) {
        return {};
    }

    TransactionGuard tx(db);
    if (auto r = tx.begin(); !r) {
        return r;
    }
    if (auto r = insert_fixture_points_locked(db, pts); !r) {
        return r;
    }
    return tx.commit();
}

Result<void> SqliteCalibrationStore::replace_fixture_losses(
    const std::string& port_id,
    const std::string& fixture_id,
    std::span<const FixturePathLossPoint> pts) {
    for (const auto& pt : pts) {
        if (auto r = validate_fixture_point(pt); !r) {
            return r;
        }
        if ((!port_id.empty() && pt.port_id != port_id) ||
            (!fixture_id.empty() && pt.fixture_id != fixture_id)) {
            return make_error(ErrorCode::InvalidArgument,
                              "Replacement fixture loss point does not match target port/fixture");
        }
    }
    std::lock_guard<std::mutex> lock(db_mu_);
    auto* db = static_cast<sqlite3*>(db_handle_);
    if (!db) {
        return make_error(ErrorCode::StorageError, "Calibration store not initialized");
    }

    TransactionGuard tx(db);
    if (auto r = tx.begin(); !r) {
        return r;
    }

    {
        StmtGuard sg;
        const char* del_q =
            "DELETE FROM fixture_path_loss "
            "WHERE (?1 = '' OR port_id = ?1) AND (?2 = '' OR fixture_id = ?2);";
        if (sqlite3_prepare_v2(db, del_q, -1, &sg.stmt, nullptr) != SQLITE_OK) {
            return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
        }
        if (auto r = bind_str(db, sg.stmt, 1, port_id); !r) return r;
        if (auto r = bind_str(db, sg.stmt, 2, fixture_id); !r) return r;
        if (sqlite3_step(sg.stmt) != SQLITE_DONE) {
            return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
        }
    }

    if (!pts.empty()) {
        if (auto r = insert_fixture_points_locked(db, pts); !r) {
            return r;
        }
    }

    return tx.commit();
}

Result<void> SqliteCalibrationStore::clear_fixture_losses(const std::string& port_id,
                                                          const std::string& fixture_id) {
    std::lock_guard<std::mutex> lock(db_mu_);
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
    if (auto r = bind_str(db, sg.stmt, 1, port_id); !r) return r;
    if (auto r = bind_str(db, sg.stmt, 2, fixture_id); !r) return r;
    if (sqlite3_step(sg.stmt) != SQLITE_DONE) {
        return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
    }
    return {};
}

Result<std::vector<FixturePathLossPoint>> SqliteCalibrationStore::load_fixture_losses(
    const std::string& port_id,
    const std::string& fixture_id) const {
    std::lock_guard<std::mutex> lock(db_mu_);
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
    if (auto r = bind_str(db, sg.stmt, 1, port_id); !r) return std::unexpected(r.error());
    if (auto r = bind_str(db, sg.stmt, 2, fixture_id); !r) return std::unexpected(r.error());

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

Result<std::vector<std::string>> SqliteCalibrationStore::list_fixtures() const {
    std::lock_guard<std::mutex> lock(db_mu_);
    auto* db = static_cast<sqlite3*>(db_handle_);
    if (!db) {
        return make_error(ErrorCode::StorageError, "Calibration store not initialized");
    }
    StmtGuard sg;
    const char* q = "SELECT DISTINCT fixture_id FROM fixture_path_loss ORDER BY fixture_id ASC;";
    if (sqlite3_prepare_v2(db, q, -1, &sg.stmt, nullptr) != SQLITE_OK) {
        return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
    }
    std::vector<std::string> out;
    while (true) {
        const int rc = sqlite3_step(sg.stmt);
        if (rc == SQLITE_ROW) {
            out.push_back(col_text(sg.stmt, 0));
        } else if (rc == SQLITE_DONE) {
            break;
        } else {
            return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
        }
    }
    return out;
}

Result<void> SqliteCalibrationStore::set_active_fixture(const std::string& fixture_id) {
    std::lock_guard<std::mutex> lock(db_mu_);
    auto* db = static_cast<sqlite3*>(db_handle_);
    if (!db) {
        return make_error(ErrorCode::StorageError, "Calibration store not initialized");
    }
    StmtGuard sg;
    const char* q =
        "INSERT INTO host_settings (key, value) VALUES ('active_fixture', ?1) "
        "ON CONFLICT(key) DO UPDATE SET value = excluded.value;";
    if (sqlite3_prepare_v2(db, q, -1, &sg.stmt, nullptr) != SQLITE_OK) {
        return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
    }
    if (auto r = bind_str(db, sg.stmt, 1, fixture_id); !r) return r;
    if (sqlite3_step(sg.stmt) != SQLITE_DONE) {
        return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
    }
    return {};
}

Result<std::string> SqliteCalibrationStore::get_active_fixture() const {
    std::lock_guard<std::mutex> lock(db_mu_);
    auto* db = static_cast<sqlite3*>(db_handle_);
    if (!db) {
        return make_error(ErrorCode::StorageError, "Calibration store not initialized");
    }
    StmtGuard sg;
    const char* q = "SELECT value FROM host_settings WHERE key = 'active_fixture' LIMIT 1;";
    if (sqlite3_prepare_v2(db, q, -1, &sg.stmt, nullptr) != SQLITE_OK) {
        return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
    }
    const int rc = sqlite3_step(sg.stmt);
    if (rc == SQLITE_ROW) {
        const std::string val = col_text(sg.stmt, 0);
        return val.empty() ? std::string("DEFAULT") : val;
    }
    if (rc == SQLITE_DONE) {
        return std::string("DEFAULT");
    }
    return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
}

} // namespace astrolabe
