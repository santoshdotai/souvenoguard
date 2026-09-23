import Foundation
import SQLite3

private let SQLITE_TRANSIENT = unsafeBitCast(-1, to: sqlite3_destructor_type.self)

/// Minimal SQLite wrapper (projects and scans live only on this device).
final class Database {
    private var db: OpaquePointer?

    init(url: URL) {
        if sqlite3_open(url.path, &db) != SQLITE_OK {
            print("MeasurePro: cannot open database at \(url.path)")
        }
        exec("PRAGMA foreign_keys = ON;")
        exec("""
        CREATE TABLE IF NOT EXISTS projects (
            id TEXT PRIMARY KEY,
            name TEXT NOT NULL,
            kind TEXT NOT NULL,
            created REAL NOT NULL
        );
        """)
        exec("""
        CREATE TABLE IF NOT EXISTS scans (
            id TEXT PRIMARY KEY,
            project_id TEXT NOT NULL REFERENCES projects(id) ON DELETE CASCADE,
            created REAL NOT NULL,
            tier TEXT NOT NULL,
            cloud_file TEXT NOT NULL,
            plan_json TEXT NOT NULL,
            verification_json TEXT,
            area_m2 REAL,
            status TEXT NOT NULL
        );
        """)
    }

    deinit { sqlite3_close(db) }

    @discardableResult
    func exec(_ sql: String) -> Bool {
        var err: UnsafeMutablePointer<CChar>?
        let rc = sqlite3_exec(db, sql, nil, nil, &err)
        if rc != SQLITE_OK {
            print("MeasurePro SQL error: \(err.map { String(cString: $0) } ?? "?")")
            sqlite3_free(err)
            return false
        }
        return true
    }

    enum Value {
        case text(String)
        case real(Double)
        case null
    }

    @discardableResult
    func run(_ sql: String, _ params: [Value] = []) -> Bool {
        var stmt: OpaquePointer?
        guard sqlite3_prepare_v2(db, sql, -1, &stmt, nil) == SQLITE_OK else { return false }
        defer { sqlite3_finalize(stmt) }
        bind(stmt, params)
        return sqlite3_step(stmt) == SQLITE_DONE
    }

    /// Runs a query; `row` reads columns through the given accessor.
    func query<T>(_ sql: String, _ params: [Value] = [], row: (Row) -> T) -> [T] {
        var stmt: OpaquePointer?
        guard sqlite3_prepare_v2(db, sql, -1, &stmt, nil) == SQLITE_OK else { return [] }
        defer { sqlite3_finalize(stmt) }
        bind(stmt, params)
        var out: [T] = []
        while sqlite3_step(stmt) == SQLITE_ROW {
            out.append(row(Row(stmt: stmt)))
        }
        return out
    }

    struct Row {
        let stmt: OpaquePointer?
        func text(_ i: Int32) -> String? {
            guard let p = sqlite3_column_text(stmt, i) else { return nil }
            return String(cString: p)
        }
        func real(_ i: Int32) -> Double? {
            sqlite3_column_type(stmt, i) == SQLITE_NULL ? nil : sqlite3_column_double(stmt, i)
        }
    }

    private func bind(_ stmt: OpaquePointer?, _ params: [Value]) {
        for (k, v) in params.enumerated() {
            let i = Int32(k + 1)
            switch v {
            case .text(let s): sqlite3_bind_text(stmt, i, s, -1, SQLITE_TRANSIENT)
            case .real(let d): sqlite3_bind_double(stmt, i, d)
            case .null: sqlite3_bind_null(stmt, i)
            }
        }
    }
}
