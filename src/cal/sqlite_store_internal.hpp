#pragma once

#include <astrolabe/core/types.hpp>

#include <sqlite3.h>

#include <cstddef>
#include <limits>
#include <string>

namespace astrolabe::cal_detail {

struct StmtGuard {
    sqlite3_stmt* stmt{nullptr};
    StmtGuard() = default;
    ~StmtGuard() { reset(); }
    StmtGuard(const StmtGuard&) = delete;
    StmtGuard& operator=(const StmtGuard&) = delete;
    StmtGuard(StmtGuard&&) = delete;
    StmtGuard& operator=(StmtGuard&&) = delete;
    void reset() noexcept {
        if (stmt) {
            sqlite3_finalize(stmt);
            stmt = nullptr;
        }
    }
};

// RAII SQLite transaction guard: rolls back automatically on early return ONLY AFTER any
// inner StmtGuard has finalized its prepared statement, preserving the original sqlite3_errmsg().
struct TransactionGuard {
    sqlite3* db{nullptr};
    bool active{false};

    explicit TransactionGuard(sqlite3* handle) : db(handle) {}
    ~TransactionGuard() {
        if (active && db) {
            sqlite3_exec(db, "ROLLBACK;", nullptr, nullptr, nullptr);
        }
    }
    TransactionGuard(const TransactionGuard&) = delete;
    TransactionGuard& operator=(const TransactionGuard&) = delete;
    TransactionGuard(TransactionGuard&&) = delete;
    TransactionGuard& operator=(TransactionGuard&&) = delete;

    [[nodiscard]] Result<void> begin() {
        char* err_msg = nullptr;
        if (sqlite3_exec(db, "BEGIN IMMEDIATE TRANSACTION;", nullptr, nullptr, &err_msg) !=
            SQLITE_OK) {
            std::string msg = err_msg ? err_msg : sqlite3_errmsg(db);
            if (err_msg) sqlite3_free(err_msg);
            return make_error(ErrorCode::StorageError, "SQLite BEGIN failed: " + msg);
        }
        active = true;
        return {};
    }

    [[nodiscard]] Result<void> commit() {
        if (!active) return {};
        char* err_msg = nullptr;
        const int rc = sqlite3_exec(db, "COMMIT;", nullptr, nullptr, &err_msg);
        if (rc != SQLITE_OK) {
            std::string msg = err_msg ? err_msg : sqlite3_errmsg(db);
            if (err_msg) sqlite3_free(err_msg);
            return make_error(ErrorCode::StorageError, "SQLite COMMIT failed: " + msg);
        }
        active = false;
        return {};
    }
};

[[nodiscard]] inline Result<sqlite3*> require_db_locked(void* handle) {
    if (!handle) {
        return make_error(ErrorCode::StorageError, "Calibration store not initialized");
    }
    return static_cast<sqlite3*>(handle);
}

[[nodiscard]] inline Result<void> prepare_sql(sqlite3* db, const char* sql, StmtGuard& sg) {
    if (sqlite3_prepare_v2(db, sql, -1, &sg.stmt, nullptr) != SQLITE_OK) {
        return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
    }
    return {};
}

[[nodiscard]] inline std::string col_text(sqlite3_stmt* stmt, int idx) {
    const unsigned char* txt = sqlite3_column_text(stmt, idx);
    if (!txt) return {};
    const int len_bytes = sqlite3_column_bytes(stmt, idx);
    return (len_bytes > 0)
               ? std::string(reinterpret_cast<const char*>(txt), static_cast<std::size_t>(len_bytes))
               : std::string{};
}

[[nodiscard]] inline Result<void> bind_str(sqlite3* db,
                                           sqlite3_stmt* stmt,
                                           int idx,
                                           const std::string& val) {
    if (val.size() > static_cast<std::size_t>(std::numeric_limits<int>::max())) {
        return make_error(ErrorCode::InvalidArgument,
                          "SQLite bound string exceeds maximum supported length");
    }
    if (sqlite3_bind_text(stmt, idx, val.data(), static_cast<int>(val.size()),
                          SQLITE_TRANSIENT) != SQLITE_OK) {
        return make_error(ErrorCode::StorageError, sqlite3_errmsg(db));
    }
    return {};
}

} // namespace astrolabe::cal_detail
