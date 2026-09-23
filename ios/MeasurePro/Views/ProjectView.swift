import SwiftUI

/// A project's scans, and the button that starts a new one.
struct ProjectView: View {
    let project: Project
    @EnvironmentObject var store: ProjectStore
    @EnvironmentObject var settings: AppSettings
    @State private var scanning = false

    var body: some View {
        let scans = store.scans(for: project)
        List {
            Section {
                Button {
                    scanning = true
                } label: {
                    Label("New scan", systemImage: "viewfinder")
                        .font(.headline)
                }
            }
            Section("Scans") {
                if scans.isEmpty {
                    Text("No scans yet.").foregroundColor(.secondary)
                }
                ForEach(scans) { s in
                    NavigationLink {
                        SavedScanView(project: project, record: s)
                    } label: {
                        HStack {
                            VStack(alignment: .leading, spacing: 4) {
                                Text(s.created.formatted(date: .abbreviated, time: .shortened))
                                if let a = s.areaM2 {
                                    Text(Units.area(a, imperial: settings.imperial))
                                        .font(.caption).foregroundColor(.secondary)
                                }
                            }
                            Spacer()
                            StatusBadge(status: s.status)
                        }
                    }
                }
                .onDelete { idx in
                    for i in idx { store.deleteScan(scans[i]) }
                }
            }
        }
        .navigationTitle(project.name)
        .fullScreenCover(isPresented: $scanning) {
            ScanFlowView(project: project) { scanning = false }
                .environmentObject(store)
                .environmentObject(settings)
        }
    }
}

struct StatusBadge: View {
    let status: String

    private var text: String {
        switch status {
        case "final": return "FINAL"
        case "needs_rescan": return "RESCAN"
        default: return "FAILED"
        }
    }

    private var color: Color {
        switch status {
        case "final": return .green
        case "needs_rescan": return .red
        default: return .gray
        }
    }

    var body: some View {
        Text(text)
            .font(.caption2.bold())
            .padding(.horizontal, 8).padding(.vertical, 3)
            .background(color.opacity(0.15))
            .foregroundColor(color)
            .clipShape(Capsule())
    }
}

/// Re-opens a saved scan: re-solves the stored point cloud and re-applies
/// the stored verification (the engine is deterministic).
struct SavedScanView: View {
    let project: Project
    let record: ScanRecord
    @EnvironmentObject var store: ProjectStore
    @EnvironmentObject var settings: AppSettings
    @State private var result: RoomResult?
    @State private var failed: String?

    var body: some View {
        Group {
            if let result {
                ResultView(result: result, projectName: project.name, onRescan: nil, onDone: nil)
            } else if let failed {
                Text(failed).foregroundColor(.secondary).padding()
            } else {
                ProgressView("Loading scan…")
            }
        }
        .navigationBarTitleDisplayMode(.inline)
        .task {
            guard result == nil else { return }
            let url = store.cloudURL(record.cloudFile)
            let options = settings.roomOptions
            let verification = record.verification
            let loaded: RoomResult? = await withCheckedContinuation { cont in
                DispatchQueue.global(qos: .userInitiated).async {
                    guard let cloud = PointCloud.load(from: url) else { cont.resume(returning: nil); return }
                    cont.resume(returning: RoomResult.solve(cloud: cloud, options: options, verification: verification))
                }
            }
            if let loaded { result = loaded } else { failed = "The scan data could not be read." }
        }
    }
}
