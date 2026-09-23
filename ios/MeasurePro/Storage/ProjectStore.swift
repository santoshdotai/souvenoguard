import Foundation

struct Project: Identifiable, Hashable {
    let id: String
    var name: String
    var kind: String   // "room" | "floor"
    let created: Date
}

struct ScanRecord: Identifiable, Hashable {
    let id: String
    let projectId: String
    let created: Date
    let tier: String
    let cloudFile: String
    var planJSON: String
    var verification: Verification?
    var areaM2: Double?
    var status: String   // "final" | "needs_rescan" | "failed"

    static func == (a: ScanRecord, b: ScanRecord) -> Bool { a.id == b.id }
    func hash(into h: inout Hasher) { h.combine(id) }
}

/// Projects and scans: SQLite for records, point clouds as files next to it.
final class ProjectStore: ObservableObject {
    @Published private(set) var projects: [Project] = []

    private let db: Database
    let cloudDir: URL

    init() {
        let base = FileManager.default.urls(for: .applicationSupportDirectory, in: .userDomainMask)[0]
            .appendingPathComponent("MeasurePro", isDirectory: true)
        cloudDir = base.appendingPathComponent("clouds", isDirectory: true)
        try? FileManager.default.createDirectory(at: cloudDir, withIntermediateDirectories: true)
        db = Database(url: base.appendingPathComponent("measurepro.sqlite"))
        reload()
    }

    func reload() {
        projects = db.query("SELECT id, name, kind, created FROM projects ORDER BY created DESC") { r in
            Project(id: r.text(0) ?? "", name: r.text(1) ?? "", kind: r.text(2) ?? "room",
                    created: Date(timeIntervalSince1970: r.real(3) ?? 0))
        }
    }

    @discardableResult
    func createProject(name: String, kind: String) -> Project {
        let p = Project(id: UUID().uuidString, name: name, kind: kind, created: Date())
        db.run("INSERT INTO projects (id, name, kind, created) VALUES (?, ?, ?, ?)",
               [.text(p.id), .text(p.name), .text(p.kind), .real(p.created.timeIntervalSince1970)])
        reload()
        return p
    }

    func deleteProject(_ p: Project) {
        for s in scans(for: p) { try? FileManager.default.removeItem(at: cloudURL(s.cloudFile)) }
        db.run("DELETE FROM scans WHERE project_id = ?", [.text(p.id)])
        db.run("DELETE FROM projects WHERE id = ?", [.text(p.id)])
        reload()
    }

    func scans(for p: Project) -> [ScanRecord] {
        db.query("""
            SELECT id, project_id, created, tier, cloud_file, plan_json, verification_json, area_m2, status
            FROM scans WHERE project_id = ? ORDER BY created DESC
            """, [.text(p.id)]) { r in
            var ver: Verification?
            if let vj = r.text(6), let data = vj.data(using: .utf8) {
                ver = try? JSONDecoder().decode(Verification.self, from: data)
            }
            return ScanRecord(id: r.text(0) ?? "", projectId: r.text(1) ?? "",
                              created: Date(timeIntervalSince1970: r.real(2) ?? 0),
                              tier: r.text(3) ?? "A", cloudFile: r.text(4) ?? "",
                              planJSON: r.text(5) ?? "", verification: ver,
                              areaM2: r.real(7), status: r.text(8) ?? "failed")
        }
    }

    func cloudURL(_ file: String) -> URL { cloudDir.appendingPathComponent(file) }

    /// Saves a finished scan: the raw cloud (so it can be re-solved later with
    /// a newer engine) plus the plan and verification.
    @discardableResult
    func saveScan(project: Project, cloud: PointCloud, plan: PlanResult, planJSON: String,
                  verification: Verification?, status: String) -> ScanRecord? {
        let id = UUID().uuidString
        let file = "\(id).mpc"
        guard cloud.save(to: cloudURL(file)) else { return nil }
        var vjson: Database.Value = .null
        if let verification, let data = try? JSONEncoder().encode(verification),
           let s = String(data: data, encoding: .utf8) {
            vjson = .text(s)
        }
        let area: Database.Value = plan.area.map { Database.Value.real($0.m2) } ?? .null
        let now = Date()
        db.run("""
            INSERT INTO scans (id, project_id, created, tier, cloud_file, plan_json, verification_json, area_m2, status)
            VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?)
            """, [.text(id), .text(project.id), .real(now.timeIntervalSince1970), .text("A"), .text(file),
                  .text(planJSON), vjson, area, .text(status)])
        objectWillChange.send()
        return scans(for: project).first { $0.id == id }
    }

    func deleteScan(_ s: ScanRecord) {
        try? FileManager.default.removeItem(at: cloudURL(s.cloudFile))
        db.run("DELETE FROM scans WHERE id = ?", [.text(s.id)])
        objectWillChange.send()
    }
}
