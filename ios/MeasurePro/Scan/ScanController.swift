import ARKit
import Foundation
import RealityKit
import simd

/// Owns the AR session and the growing point cloud during a room scan.
///
/// ARKit delivers frames on `queue` (a private serial queue). Every access to
/// `cloud` happens on that queue; UI state is published on the main thread.
final class ScanController: NSObject, ObservableObject, ARSessionDelegate {
    let arView: ARView

    // UI state (main thread)
    @Published private(set) var pointCount = 0
    @Published private(set) var trackingMessage: String? = "Starting…"
    @Published private(set) var tooFast = false
    @Published private(set) var loopClosed = false
    @Published private(set) var pathLength: Float = 0
    @Published private(set) var preview: PlanResult?
    @Published private(set) var isRunning = false

    var roomOptions = RoomOptions()

    // Scan state (queue only)
    private let queue = DispatchQueue(label: "com.souveno.measurepro.scan", qos: .userInitiated)
    private var cloud = PointCloud()
    private var lastKeyPos: SIMD3<Float>?
    private var lastKeyFwd: SIMD3<Float>?
    private var lastKeyTime: TimeInterval = 0
    private var startPos: SIMD3<Float>?
    private var lastPos: SIMD3<Float>?
    private var path: Float = 0
    private var recent: [(TimeInterval, SIMD3<Float>)] = []
    private var previewBusy = false
    private var lastPreviewCount = 0
    private var lastPreviewTime: TimeInterval = 0
    // Last values published, to avoid flooding the main thread.
    private var pubTracking: String? = "Starting…"
    private var pubTooFast = false
    private var pubLoop = false

    static var deviceHasLiDAR: Bool {
        ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth)
    }

    override init() {
        arView = ARView(frame: .zero, cameraMode: .ar, automaticallyConfigureSession: false)
        super.init()
        arView.session.delegate = self
        arView.session.delegateQueue = queue
        // Shows the reconstructed surfaces as a live mesh: what has been captured.
        arView.debugOptions.insert(.showSceneUnderstanding)
        arView.renderOptions.insert(.disableMotionBlur)
    }

    /// Starts a new scan (`continueExisting == false`) or resumes the current
    /// one after "Rescan", keeping the points already captured.
    func start(continueExisting: Bool) {
        let config = ARWorldTrackingConfiguration()
        config.worldAlignment = .gravity
        if ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth) {
            config.frameSemantics.insert(.sceneDepth)
        }
        if ARWorldTrackingConfiguration.supportsSceneReconstruction(.mesh) {
            config.sceneReconstruction = .mesh
        }
        if !continueExisting {
            queue.sync {
                cloud = PointCloud()
                lastKeyPos = nil
                lastKeyFwd = nil
                startPos = nil
                lastPos = nil
                path = 0
                recent.removeAll()
                lastPreviewCount = 0
            }
            preview = nil
            pointCount = 0
            loopClosed = false
            pathLength = 0
            arView.session.run(config, options: [.resetTracking, .removeExistingAnchors])
        } else {
            // Same session, same world frame: new points line up with the old ones.
            arView.session.run(config)
        }
        isRunning = true
    }

    func pause() {
        arView.session.pause()
        isRunning = false
    }

    /// A private copy of the cloud for solving (safe to use on any thread).
    func snapshotCloud() -> PointCloud {
        queue.sync { cloud.clone() }
    }

    // MARK: - ARSessionDelegate (runs on `queue`)

    func session(_ session: ARSession, didUpdate frame: ARFrame) {
        let camera = frame.camera
        var tracking: String?
        switch camera.trackingState {
        case .normal:
            tracking = nil
        case .notAvailable:
            tracking = "Tracking unavailable"
        case .limited(let reason):
            switch reason {
            case .excessiveMotion: tracking = "Moving too fast - slow down"
            case .insufficientFeatures: tracking = "Too dark or plain - add light or aim at detail"
            case .initializing: tracking = "Initializing - move the phone slowly"
            case .relocalizing: tracking = "Relocalizing - point at an area you already scanned"
            @unknown default: tracking = "Tracking limited"
            }
        }

        let t = camera.transform
        let pos = SIMD3<Float>(t.columns.3.x, t.columns.3.y, t.columns.3.z)
        let fwd = -SIMD3<Float>(t.columns.2.x, t.columns.2.y, t.columns.2.z)
        let now = frame.timestamp

        // Walking speed over the last second (horizontal only).
        recent.append((now, pos))
        recent.removeAll { now - $0.0 > 1.0 }
        var speed: Float = 0
        if let first = recent.first, now - first.0 > 0.3 {
            let d = pos - first.1
            speed = simd_length(SIMD2<Float>(d.x, d.z)) / Float(now - first.0)
        }
        let fast = speed > 0.5

        // Path length and loop closure (back near the start after walking the room).
        if case .normal = camera.trackingState {
            if startPos == nil { startPos = pos }
            if let lp = lastPos {
                let d = pos - lp
                path += simd_length(SIMD2<Float>(d.x, d.z))
            }
            lastPos = pos
        }
        var loop = pubLoop
        if let s = startPos, path > 6 {
            let d = pos - s
            if simd_length(SIMD2<Float>(d.x, d.z)) < 0.6 { loop = true }
        }

        // Keyframe gate: only integrate depth when the view has changed enough.
        var added = 0
        if case .normal = camera.trackingState, let depth = frame.sceneDepth {
            let moved = lastKeyPos.map { simd_distance($0, pos) } ?? .infinity
            let turned = lastKeyFwd.map { acos(min(1, max(-1, simd_dot($0, fwd)))) } ?? .infinity
            if now - lastKeyTime > 0.15 && (moved > 0.05 || turned > 0.05) {
                added = integrate(depth: depth, camera: camera)
                lastKeyPos = pos
                lastKeyFwd = fwd
                lastKeyTime = now
            }
        }

        let count = cloud.count
        let pathNow = path
        let trackingChanged = tracking != pubTracking
        let fastChanged = fast != pubTooFast
        let loopChanged = loop != pubLoop
        pubTracking = tracking
        pubTooFast = fast
        pubLoop = loop
        if added > 0 || trackingChanged || fastChanged || loopChanged {
            DispatchQueue.main.async {
                self.pointCount = count
                self.pathLength = pathNow
                if trackingChanged { self.trackingMessage = tracking }
                if fastChanged { self.tooFast = fast }
                if loopChanged { self.loopClosed = loop }
            }
        }
        maybeRunPreview(now: now)
    }

    func session(_ session: ARSession, didFailWithError error: Error) {
        DispatchQueue.main.async {
            self.trackingMessage = "AR error: \(error.localizedDescription)"
            self.isRunning = false
        }
    }

    // MARK: - Private (queue)

    private func integrate(depth: ARDepthData, camera: ARCamera) -> Int {
        let depthMap = depth.depthMap
        let confMap = depth.confidenceMap
        CVPixelBufferLockBaseAddress(depthMap, .readOnly)
        if let confMap { CVPixelBufferLockBaseAddress(confMap, .readOnly) }
        defer {
            CVPixelBufferUnlockBaseAddress(depthMap, .readOnly)
            if let confMap { CVPixelBufferUnlockBaseAddress(confMap, .readOnly) }
        }
        guard let depthBase = CVPixelBufferGetBaseAddress(depthMap) else { return 0 }
        let width = CVPixelBufferGetWidth(depthMap)
        let height = CVPixelBufferGetHeight(depthMap)
        let depthRow = CVPixelBufferGetBytesPerRow(depthMap)
        var confPtr: UnsafePointer<UInt8>?
        var confRow = 0
        if let confMap, let cb = CVPixelBufferGetBaseAddress(confMap) {
            confPtr = UnsafePointer(cb.assumingMemoryBound(to: UInt8.self))
            confRow = CVPixelBufferGetBytesPerRow(confMap)
        }
        // Intrinsics refer to the full camera image; scale them to the depth map.
        let K = camera.intrinsics
        let res = camera.imageResolution
        let sx = Float(width) / Float(res.width)
        let sy = Float(height) / Float(res.height)
        return cloud.addARKitDepth(depth: UnsafeRawPointer(depthBase), depthRowBytes: depthRow,
                                   confidence: confPtr, confidenceRowBytes: confRow,
                                   width: width, height: height,
                                   fx: K[0][0] * sx, fy: K[1][1] * sy,
                                   cx: K[2][0] * sx, cy: K[2][1] * sy,
                                   cameraToWorld: camera.transform)
    }

    /// Solves a copy of the cloud in the background every few seconds so the
    /// user sees which walls are found and whether the outline has closed.
    private func maybeRunPreview(now: TimeInterval) {
        let count = cloud.count
        guard !previewBusy, count > 20_000, count - lastPreviewCount > 15_000,
              now - lastPreviewTime > 3 else { return }
        previewBusy = true
        lastPreviewCount = count
        lastPreviewTime = now
        let snapshot = cloud.clone()
        let options = roomOptions
        DispatchQueue.global(qos: .utility).async {
            let plan = RoomSolver(options: options).build(cloud: snapshot)
            DispatchQueue.main.async { self.preview = plan }
            self.queue.async { self.previewBusy = false }
        }
    }
}
