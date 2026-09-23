import SwiftUI

/// §2 steps 7-8: dimensioned plan, area, ceiling height, per-wall confidence,
/// weak walls in red with a rescan action; export and accuracy test.
struct ResultView: View {
    @ObservedObject var result: RoomResult
    let projectName: String
    let onRescan: (() -> Void)?
    let onDone: (() -> Void)?

    @EnvironmentObject var settings: AppSettings
    @State private var selected: WallInfo?
    @State private var showExport = false
    @State private var showAccuracy = false
    @State private var showVerify = false

    var body: some View {
        let plan = result.plan
        let requireVer = settings.requireVerificationForArea
        List {
            Section {
                HStack {
                    StatusBadge(status: result.statusString(requireVerification: requireVer))
                    Spacer()
                    if let v = result.verification {
                        Text("Verified on wall #\(v.wallId + 1)").font(.caption).foregroundColor(.secondary)
                    } else {
                        Text("Not verified").font(.caption).foregroundColor(.orange)
                    }
                }
                PlanCanvas(plan: plan, imperial: settings.imperial, selectedWall: selected?.id,
                           onTapWall: { id in selected = plan.walls.first { $0.id == id } })
                    .frame(height: 320)
                Text("Tap a wall for its length, uncertainty and confidence.")
                    .font(.caption).foregroundColor(.secondary)
            }

            Section("Room") {
                if let a = plan.area {
                    let fin = result.areaIsFinal(requireVerification: requireVer)
                    valueRow("Area", Units.area(a.m2, imperial: settings.imperial),
                             Units.areaSigma(a.sigmaM2, imperial: settings.imperial), final: fin,
                             note: (!fin && a.isFinal && result.verification == nil) ? "Needs the verification measurement" : nil)
                }
                if let c = plan.ceilingHeight {
                    valueRow("Ceiling height", Units.length(c.m, imperial: settings.imperial),
                             Units.sigma(c.sigmaM, imperial: settings.imperial), final: c.isFinal, note: nil)
                } else {
                    valueRow("Ceiling height", "not captured", "", final: false,
                             note: "Tilt up to the ceiling while scanning")
                }
            }

            Section("Walls") {
                ForEach(plan.walls) { w in
                    Button { selected = w } label: {
                        HStack {
                            Text("#\(w.id + 1)").font(.body.monospacedDigit()).frame(width: 36, alignment: .leading)
                            Text(Units.length(w.lengthM, imperial: settings.imperial))
                            Text(Units.sigma(w.sigmaM, imperial: settings.imperial))
                                .font(.caption).foregroundColor(.secondary)
                            Spacer()
                            Image(systemName: w.isFinal ? "checkmark.circle.fill" : "exclamationmark.triangle.fill")
                                .foregroundColor(w.isFinal ? .green : .red)
                        }
                    }
                    .foregroundColor(.primary)
                }
            }

            if !plan.warnings.isEmpty {
                Section("Notes") {
                    ForEach(plan.warnings, id: \.self) { Text($0).font(.footnote) }
                }
            }

            Section {
                if let onRescan, !plan.weakWalls.isEmpty || plan.ceilingHeight == nil {
                    Button {
                        onRescan()
                    } label: {
                        Label("Rescan weak walls (\(plan.weakWalls.count))", systemImage: "arrow.clockwise")
                    }
                }
                Button { showVerify = true } label: {
                    Label(result.verification == nil ? "Add verification measurement" : "Change verification measurement",
                          systemImage: "ruler")
                }
                Button { showExport = true } label: { Label("Export (PDF, DXF, SVG, JSON)", systemImage: "square.and.arrow.up") }
                Button { showAccuracy = true } label: { Label("Accuracy test mode", systemImage: "checklist") }
            }
        }
        .navigationTitle(projectName)
        .navigationBarTitleDisplayMode(.inline)
        .toolbar {
            if let onDone {
                ToolbarItem(placement: .confirmationAction) { Button("Save", action: onDone) }
            }
        }
        .sheet(item: $selected) { w in
            WallDetailView(wall: w, imperial: settings.imperial)
                .presentationDetents([.medium])
        }
        .sheet(isPresented: $showExport) {
            ExportView(result: result, projectName: projectName).environmentObject(settings)
        }
        .sheet(isPresented: $showAccuracy) {
            NavigationStack { AccuracyTestView(result: result, projectName: projectName) }
                .environmentObject(settings)
        }
        .sheet(isPresented: $showVerify) {
            NavigationStack { VerificationView(result: result, onDone: { showVerify = false }) }
                .environmentObject(settings)
        }
    }

    private func valueRow(_ title: String, _ value: String, _ sigma: String, final: Bool, note: String?) -> some View {
        VStack(alignment: .leading, spacing: 2) {
            HStack {
                Text(title)
                Spacer()
                Text(value).bold()
                Text(sigma).font(.caption).foregroundColor(.secondary)
                Image(systemName: final ? "checkmark.circle.fill" : "exclamationmark.triangle.fill")
                    .foregroundColor(final ? .green : .red)
            }
            if let note { Text(note).font(.caption).foregroundColor(.orange) }
        }
    }
}

/// Tap-a-wall detail: length ± sigma, confidence, openings, why it is weak.
struct WallDetailView: View {
    let wall: WallInfo
    let imperial: Bool

    var body: some View {
        NavigationStack {
            List {
                Section {
                    row("Length", Units.length(wall.lengthM, imperial: imperial))
                    row("Uncertainty (1σ)", Units.sigma(wall.sigmaM, imperial: imperial))
                    row("Confidence within tolerance", String(format: "%.2f%%", wall.confidence * 100))
                    row("Status", wall.isFinal ? "FINAL" : "RESCAN")
                    row("Surface seen", "\(Int(wall.coverage * 100))%")
                    if wall.manhattanSnapped { row("Squared to neighbours", "yes (statistically consistent)") }
                }
                if let why = wall.weaknessReason {
                    Section("Why it is not final") { Text(why) }
                }
                let openings = wall.openings.filter { $0.type != "occluded" }
                if !openings.isEmpty {
                    Section("Openings") {
                        ForEach(Array(openings.enumerated()), id: \.offset) { item in
                            row(item.element.type.capitalized,
                                "\(Units.length(item.element.widthM, imperial: imperial)) wide, "
                                    + "\(Units.length(item.element.topM - item.element.bottomM, imperial: imperial)) high")
                        }
                    }
                }
            }
            .navigationTitle("Wall #\(wall.id + 1)")
            .navigationBarTitleDisplayMode(.inline)
        }
    }

    private func row(_ k: String, _ v: String) -> some View {
        HStack { Text(k); Spacer(); Text(v).foregroundColor(.secondary) }
    }
}
