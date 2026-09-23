import SwiftUI

/// §8.5 Accuracy Test Mode: enter hand-measured ground truth, see the error
/// of every value against the tolerance, and export the CSV report.
struct AccuracyTestView: View {
    @ObservedObject var result: RoomResult
    let projectName: String
    @EnvironmentObject var settings: AppSettings
    @Environment(\.dismiss) private var dismiss
    @State private var wallText: [Int: String] = [:]
    @State private var areaText = ""
    @State private var ceilingText = ""
    @State private var share: ShareItem?

    var body: some View {
        let plan = result.plan
        Form {
            Section {
                Text("Measure each wall with a laser meter (corner to corner) and enter the values. Units: \(settings.imperial ? "feet (decimal, e.g. 13.42)" : "metres").")
                    .font(.footnote).foregroundColor(.secondary)
            }
            Section("Walls") {
                ForEach(plan.walls) { w in
                    VStack(alignment: .leading, spacing: 4) {
                        HStack {
                            Text("#\(w.id + 1)").frame(width: 36, alignment: .leading)
                            Text("app: \(Units.length(w.lengthM, imperial: settings.imperial))")
                                .font(.caption).foregroundColor(.secondary)
                            Spacer()
                            TextField("truth", text: binding(w.id))
                                .keyboardType(.decimalPad).multilineTextAlignment(.trailing).frame(width: 90)
                        }
                        if let t = truth(w.id) { errorLine(measured: w.lengthM, truth: t, isFinal: w.isFinal, area: false) }
                    }
                }
            }
            Section("Room") {
                if let a = plan.area {
                    HStack {
                        Text("Area (\(settings.imperial ? "sq ft" : "m²"))")
                        Spacer()
                        TextField("truth", text: $areaText).keyboardType(.decimalPad)
                            .multilineTextAlignment(.trailing).frame(width: 90)
                    }
                    if let t = areaTruth {
                        errorLine(measured: a.m2, truth: t,
                                  isFinal: result.areaIsFinal(requireVerification: settings.requireVerificationForArea),
                                  area: true)
                    }
                }
                if let c = plan.ceilingHeight {
                    HStack {
                        Text("Ceiling height")
                        Spacer()
                        TextField("truth", text: $ceilingText).keyboardType(.decimalPad)
                            .multilineTextAlignment(.trailing).frame(width: 90)
                    }
                    if let t = ceilingTruth { errorLine(measured: c.m, truth: t, isFinal: c.isFinal, area: false) }
                }
            }
            Section {
                Button("Export CSV report") {
                    let truths = plan.walls.map { truth($0.id) }
                    let csv = result.solver.accuracyCSV(spaceName: projectName, wallTruth: truths,
                                                        area: areaTruth, ceiling: ceilingTruth) ?? ""
                    let url = FileManager.default.temporaryDirectory
                        .appendingPathComponent("accuracy_\(Int(Date().timeIntervalSince1970)).csv")
                    try? Data(csv.utf8).write(to: url)
                    share = ShareItem(urls: [url])
                }
            }
        }
        .navigationTitle("Accuracy test")
        .navigationBarTitleDisplayMode(.inline)
        .toolbar { ToolbarItem(placement: .cancellationAction) { Button("Close") { dismiss() } } }
        .sheet(item: $share) { item in ShareSheet(items: item.urls) }
    }

    private func binding(_ id: Int) -> Binding<String> {
        Binding(get: { wallText[id] ?? "" }, set: { wallText[id] = $0 })
    }

    /// Input (m or decimal ft) to metres.
    private func toMeters(_ text: String) -> Double? {
        guard let v = Double(text.replacingOccurrences(of: ",", with: ".")), v > 0 else { return nil }
        return settings.imperial ? v / Units.feetPerMeter : v
    }

    private func truth(_ id: Int) -> Double? { toMeters(wallText[id] ?? "") }
    private var ceilingTruth: Double? { toMeters(ceilingText) }
    private var areaTruth: Double? {
        guard let v = Double(areaText.replacingOccurrences(of: ",", with: ".")), v > 0 else { return nil }
        return settings.imperial ? v / Units.sqftPerM2 : v
    }

    private func errorLine(measured: Double, truth: Double, isFinal: Bool, area: Bool) -> some View {
        let err = abs(measured - truth)
        let tol = area ? 0.01 * truth : max(0.01 * truth, 0.02)
        let within = err <= tol
        let pct = 100 * err / truth
        let errText = area ? Units.areaSigma(err, imperial: settings.imperial).replacingOccurrences(of: "±", with: "")
                           : Units.length(err, imperial: settings.imperial)
        let verdict: String = within ? "within tolerance" : (isFinal ? "FALSE FINAL - report this" : "outside tolerance (was flagged)")
        return Text("error \(errText) (\(String(format: "%.2f", pct))%) · \(verdict)")
            .font(.caption)
            .foregroundColor(within ? .green : (isFinal ? .red : .orange))
    }
}
