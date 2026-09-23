import SwiftUI

/// §2 step 6: one physical measurement of any wall (laser or tape). Fixes the
/// overall scale; the engine rejects values that disagree with the scan.
struct VerificationView: View {
    @ObservedObject var result: RoomResult
    let onDone: () -> Void

    @EnvironmentObject var settings: AppSettings
    @State private var wallId: Int = 0
    @State private var method = "laser"
    @State private var metric = ""
    @State private var feet = ""
    @State private var inches = ""
    @State private var message: String?

    var body: some View {
        Form {
            Section {
                PlanCanvas(plan: result.plan, imperial: settings.imperial, selectedWall: wallId,
                           onTapWall: { wallId = $0 })
                    .frame(height: 260)
                Picker("Wall", selection: $wallId) {
                    ForEach(result.plan.walls) { w in
                        Text("#\(w.id + 1) - \(Units.length(w.lengthM, imperial: settings.imperial))").tag(w.id)
                    }
                }
            } header: {
                Text("Pick a wall (tap it on the plan)")
            } footer: {
                Text("The longest wall is best. Measure along the wall, corner to corner, at about waist height.")
            }

            Section("Your measurement") {
                Picker("Measured with", selection: $method) {
                    Text("Laser meter").tag("laser")
                    Text("Tape").tag("tape")
                }
                .pickerStyle(.segmented)
                if settings.imperial {
                    HStack {
                        TextField("feet", text: $feet).keyboardType(.numberPad)
                        Text("ft")
                        TextField("inches", text: $inches).keyboardType(.decimalPad)
                        Text("in")
                    }
                } else {
                    HStack {
                        TextField("e.g. 4.213", text: $metric).keyboardType(.decimalPad)
                        Text("m")
                    }
                }
            }

            if let message {
                Section { Text(message).foregroundColor(.orange) }
            }

            Section {
                Button("Apply measurement", action: apply)
                    .disabled(parsed == nil)
                Button(settings.requireVerificationForArea ? "Skip (area will not be final)" : "Skip") { onDone() }
                    .foregroundColor(.secondary)
            }
        }
        .navigationTitle("Verification")
        .navigationBarTitleDisplayMode(.inline)
        .onAppear {
            if let v = result.verification { wallId = v.wallId } else if let id = result.longestWallId { wallId = id }
        }
    }

    private var parsed: Double? {
        settings.imperial ? Units.meters(feetText: feet, inchesText: inches) : Units.meters(metricText: metric)
    }

    private func apply() {
        guard let m = parsed else { return }
        let sigma = method == "laser" ? settings.laserSigma : 0.003
        result.applyVerification(Verification(wallId: wallId, meters: m, sigmaMeters: sigma, method: method))
        if let bad = result.plan.warnings.first(where: { $0.hasPrefix("Verification") }) {
            message = bad   // inconsistent: stay on this screen so the user can re-measure
        } else {
            onDone()
        }
    }
}
