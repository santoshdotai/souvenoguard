import SwiftUI

/// The guided room measurement (§2 SOP): device check -> scan -> solve ->
/// verification measurement -> result, with "Rescan" looping back into the
/// same AR session so new points add to the old ones.
struct ScanFlowView: View {
    let project: Project
    let onClose: () -> Void

    @EnvironmentObject var store: ProjectStore
    @EnvironmentObject var settings: AppSettings
    @StateObject private var controller = ScanController()
    @State private var stage: Stage = .deviceCheck
    @State private var result: RoomResult?
    @State private var failure: String?
    @State private var hasScanned = false
    @State private var saved = false

    enum Stage { case deviceCheck, scanning, processing, failed, verify, result }

    var body: some View {
        switch stage {
        case .deviceCheck:
            DeviceCheckView(onStart: { startScanning(continueExisting: false) }, onCancel: close)
        case .scanning:
            ScanScreen(controller: controller, imperial: settings.imperial,
                       onFinish: finishScanning, onCancel: close)
        case .processing:
            VStack(spacing: 16) {
                ProgressView()
                Text("Solving the floor plan…").font(.headline)
                Text("Fitting walls, closing the outline and estimating the uncertainty of every number.")
                    .font(.subheadline).foregroundColor(.secondary).multilineTextAlignment(.center)
            }
            .padding()
        case .failed:
            VStack(spacing: 16) {
                Image(systemName: "exclamationmark.triangle").font(.largeTitle).foregroundColor(.orange)
                Text("Could not build a plan yet").font(.headline)
                Text(failure ?? "").multilineTextAlignment(.center).foregroundColor(.secondary)
                Button("Continue scanning") { startScanning(continueExisting: true) }
                    .buttonStyle(.borderedProminent)
                Button("Start over") { startScanning(continueExisting: false) }
                Button("Cancel", role: .cancel, action: close)
            }
            .padding()
        case .verify:
            if let result {
                NavigationStack {
                    VerificationView(result: result, onDone: { stage = .result })
                }
            }
        case .result:
            if let result {
                NavigationStack {
                    ResultView(result: result, projectName: project.name,
                               onRescan: { startScanning(continueExisting: true) },
                               onDone: { saveAndClose(result) })
                }
            }
        }
    }

    private func startScanning(continueExisting: Bool) {
        controller.roomOptions = settings.roomOptions
        controller.start(continueExisting: continueExisting && hasScanned)
        hasScanned = true
        stage = .scanning
    }

    private func finishScanning() {
        controller.pause()
        stage = .processing
        let cloud = controller.snapshotCloud()
        let options = settings.roomOptions
        DispatchQueue.global(qos: .userInitiated).async {
            // After a rescan the wall ids change, so the old verification is
            // not re-applied automatically; the user confirms it again.
            let solved = RoomResult.solve(cloud: cloud, options: options)
            DispatchQueue.main.async {
                if solved.plan.ok {
                    result = solved
                    stage = .verify
                } else {
                    failure = solved.plan.error ?? "Unknown error"
                    stage = .failed
                }
            }
        }
    }

    private func saveAndClose(_ r: RoomResult) {
        if !saved {
            store.saveScan(project: project, cloud: r.cloud, plan: r.plan, planJSON: r.planJSON,
                           verification: r.verification,
                           status: r.statusString(requireVerification: settings.requireVerificationForArea))
            saved = true
        }
        close()
    }

    private func close() {
        controller.pause()
        onClose()
    }
}

/// §2 step 2: checks the device tier and explains what is needed.
struct DeviceCheckView: View {
    let onStart: () -> Void
    let onCancel: () -> Void

    var body: some View {
        let lidar = ScanController.deviceHasLiDAR
        NavigationStack {
            List {
                Section {
                    HStack {
                        Image(systemName: lidar ? "checkmark.seal.fill" : "xmark.octagon.fill")
                            .foregroundColor(lidar ? .green : .red).font(.title)
                        VStack(alignment: .leading) {
                            Text(lidar ? "Tier A - LiDAR detected" : "No LiDAR sensor").font(.headline)
                            Text(lidar ? "Best accuracy class. No extra hardware needed for rooms."
                                       : "This version needs a LiDAR iPhone/iPad Pro. Other phones come in Phase 4.")
                                .font(.subheadline).foregroundColor(.secondary)
                        }
                    }
                }
                if lidar {
                    Section("How to scan") {
                        Label("Hold the phone at chest height, camera facing the walls.", systemImage: "iphone")
                        Label("Walk the perimeter slowly (under 0.5 m/s, about half normal walking speed).", systemImage: "figure.walk")
                        Label("Every few steps, tilt up to the ceiling and down to the floor.", systemImage: "arrow.up.and.down")
                        Label("Make sure both ends of every wall (the corners) are seen.", systemImage: "square.dashed")
                        Label("Finish where you started so the loop closes.", systemImage: "arrow.triangle.2.circlepath")
                        Label("Have a laser meter or tape ready for one wall afterwards.", systemImage: "ruler")
                    }
                }
            }
            .navigationTitle("Device check")
            .navigationBarTitleDisplayMode(.inline)
            .toolbar {
                ToolbarItem(placement: .cancellationAction) { Button("Cancel", action: onCancel) }
            }
            .safeAreaInset(edge: .bottom) {
                Button(action: onStart) {
                    Text("Start scanning").frame(maxWidth: .infinity).padding(.vertical, 6)
                }
                .buttonStyle(.borderedProminent)
                .disabled(!lidar)
                .padding()
            }
        }
    }
}

/// §2 steps 4-5: live scan with AR mesh overlay, speed warning, tracking
/// messages, loop-closure indicator and a live mini floor plan.
struct ScanScreen: View {
    @ObservedObject var controller: ScanController
    let imperial: Bool
    let onFinish: () -> Void
    let onCancel: () -> Void

    var body: some View {
        ZStack {
            ARScanView(controller: controller).ignoresSafeArea()
            VStack(spacing: 8) {
                HStack {
                    Button("Cancel", action: onCancel)
                        .padding(.horizontal, 12).padding(.vertical, 6)
                        .background(.ultraThinMaterial).clipShape(Capsule())
                    Spacer()
                    Text("\(controller.pointCount / 1000)k pts · \(String(format: "%.1f", controller.pathLength)) m")
                        .font(.caption.monospacedDigit())
                        .padding(.horizontal, 10).padding(.vertical, 6)
                        .background(.ultraThinMaterial).clipShape(Capsule())
                }
                if controller.tooFast {
                    banner("Too fast - slow down (under 0.5 m/s)", color: .red)
                }
                if let msg = controller.trackingMessage {
                    banner(msg, color: .orange)
                }
                if controller.loopClosed {
                    banner("Back at the start - loop closed. Tap Finish when every wall is covered.", color: .green)
                }
                Spacer()
                previewCard
                Button(action: onFinish) {
                    Text("Finish").font(.headline).frame(maxWidth: .infinity).padding(.vertical, 8)
                }
                .buttonStyle(.borderedProminent)
                .disabled(controller.pointCount < 5_000)
            }
            .padding()
        }
    }

    private var previewCard: some View {
        VStack(alignment: .leading, spacing: 6) {
            if let p = controller.preview {
                if p.ok {
                    PlanCanvas(plan: p, imperial: imperial, showLabels: false)
                        .frame(height: 140)
                    let weak = p.weakWalls.count
                    Text(weak == 0 ? "\(p.walls.count) walls, outline closed. Looking good."
                                   : "\(p.walls.count) walls, \(weak) still weak (red). Keep scanning them.")
                        .font(.caption)
                } else {
                    Text(p.error ?? "Scanning…").font(.caption)
                }
            } else {
                Text("Scan the walls; a live plan appears here after a few seconds.").font(.caption)
            }
        }
        .padding(10)
        .frame(maxWidth: .infinity, alignment: .leading)
        .background(.ultraThinMaterial)
        .clipShape(RoundedRectangle(cornerRadius: 12))
    }

    private func banner(_ text: String, color: Color) -> some View {
        Text(text)
            .font(.callout.bold())
            .foregroundColor(.white)
            .padding(.horizontal, 12).padding(.vertical, 8)
            .frame(maxWidth: .infinity)
            .background(color.opacity(0.85))
            .clipShape(RoundedRectangle(cornerRadius: 10))
    }
}
