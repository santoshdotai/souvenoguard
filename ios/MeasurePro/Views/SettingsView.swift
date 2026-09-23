import SwiftUI

struct SettingsView: View {
    @EnvironmentObject var settings: AppSettings
    @Environment(\.dismiss) private var dismiss

    var body: some View {
        NavigationStack {
            Form {
                Section("Units") {
                    Picker("Show lengths in", selection: $settings.imperial) {
                        Text("Metres").tag(false)
                        Text("Feet & inches").tag(true)
                    }
                    .pickerStyle(.segmented)
                }
                Section {
                    Picker("Required confidence", selection: $settings.requiredConfidence) {
                        Text("99.9% (recommended)").tag(0.999)
                        Text("99% (spec minimum)").tag(0.99)
                    }
                    Toggle("Area needs verification measurement", isOn: $settings.requireVerificationForArea)
                } header: {
                    Text("Final values")
                } footer: {
                    Text("A value is shown as FINAL only when the app is at least this confident it is within max(1% of the span, 2 cm), or 1% for area. At 99%, about 1 in 100 borderline values can still be off; 99.9% had none in testing but marks fewer values final. Changes apply to the next scan.")
                }
                Section("Verification") {
                    Picker("Laser meter accuracy", selection: $settings.laserSigma) {
                        Text("±1.5 mm").tag(0.0015)
                        Text("±2 mm").tag(0.002)
                        Text("±3 mm").tag(0.003)
                    }
                }
                Section("About") {
                    HStack { Text("Engine"); Spacer(); Text(RoomSolver.coreVersion).foregroundColor(.secondary) }
                    Text("Works fully offline. Scans, plans and exports stay on this phone unless you share them.")
                        .font(.footnote).foregroundColor(.secondary)
                    Text("Accuracy has not been validated on real rooms yet (Phase 2 validation pending). Use Accuracy Test Mode to compare with a laser meter.")
                        .font(.footnote).foregroundColor(.orange)
                }
            }
            .navigationTitle("Settings")
            .navigationBarTitleDisplayMode(.inline)
            .toolbar { ToolbarItem(placement: .confirmationAction) { Button("Done") { dismiss() } } }
        }
    }
}
