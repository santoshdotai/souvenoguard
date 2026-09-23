import Foundation
import simd

/// Takes ownership of a C string from the core and frees it.
private func takeString(_ p: UnsafeMutablePointer<CChar>?) -> String? {
    guard let p else { return nil }
    defer { mp_string_free(p) }
    return String(cString: p)
}

/// Fused LiDAR points in the core frame (metres, Z up). Not thread-safe:
/// use from one queue at a time (ScanController owns a serial queue for this).
final class PointCloud {
    fileprivate let handle: OpaquePointer

    init(voxel: Double = 0.05, maxPerVoxel: Int = 4, maxPoints: Int = 600_000) {
        handle = mp_cloud_create(voxel, Int32(maxPerVoxel), Int32(maxPoints))!
    }

    private init(handle: OpaquePointer) { self.handle = handle }

    deinit { mp_cloud_destroy(handle) }

    var count: Int { Int(mp_cloud_size(handle)) }

    func clone() -> PointCloud { PointCloud(handle: mp_cloud_clone(handle)!) }

    /// Unprojects one ARKit depth frame. Intrinsics must already be scaled to
    /// the depth map resolution; `cameraToWorld` is ARFrame.camera.transform.
    @discardableResult
    func addARKitDepth(depth: UnsafeRawPointer, depthRowBytes: Int,
                       confidence: UnsafePointer<UInt8>?, confidenceRowBytes: Int,
                       width: Int, height: Int,
                       fx: Float, fy: Float, cx: Float, cy: Float,
                       cameraToWorld: simd_float4x4,
                       stride: Int = 2, minConfidence: Int = 2,
                       minDepth: Float = 0.3, maxDepth: Float = 5.0) -> Int {
        let c = cameraToWorld.columns
        let m: [Float] = [c.0.x, c.0.y, c.0.z, c.0.w,
                          c.1.x, c.1.y, c.1.z, c.1.w,
                          c.2.x, c.2.y, c.2.z, c.2.w,
                          c.3.x, c.3.y, c.3.z, c.3.w]
        let added = m.withUnsafeBufferPointer { mp in
            mp_cloud_add_arkit_depth(handle, depth, depthRowBytes, confidence, confidenceRowBytes,
                                     Int32(width), Int32(height), fx, fy, cx, cy, mp.baseAddress,
                                     Int32(stride), Int32(minConfidence), minDepth, maxDepth)
        }
        return Int(added)
    }

    func save(to url: URL) -> Bool {
        mp_cloud_save(handle, url.path) == 0
    }

    static func load(from url: URL) -> PointCloud? {
        guard let h = mp_cloud_load(url.path) else { return nil }
        return PointCloud(handle: h)
    }
}

struct RoomOptions {
    var tier: Int32 = 0                  // 0 = A (LiDAR)
    var requiredConfidence: Double = 0.999
    var sigmaInflation: Double = 1.0
}

/// One room solve: build the plan, apply the verification measurement,
/// export. Wraps the C++ FloorPlanExtractor through the C API.
final class RoomSolver {
    private let handle: OpaquePointer

    init(options: RoomOptions) {
        var o = mp_room_options(tier: options.tier,
                                required_confidence: options.requiredConfidence,
                                sigma_inflation: options.sigmaInflation)
        handle = mp_room_create(&o)!
    }

    deinit { mp_room_destroy(handle) }

    func build(cloud: PointCloud) -> PlanResult {
        PlanResult.decode(takeString(mp_room_build(handle, cloud.handle)))
    }

    func verify(wallId: Int, measuredMeters: Double, sigmaMeters: Double) -> PlanResult {
        PlanResult.decode(takeString(mp_room_verify(handle, Int32(wallId), measuredMeters, sigmaMeters)))
    }

    enum ExportFormat: Int32 { case json = 0, svg = 1, dxf = 2 }

    func export(_ format: ExportFormat, imperial: Bool, projectName: String) -> String? {
        takeString(mp_room_export(handle, format.rawValue, imperial ? 1 : 0, projectName))
    }

    /// Accuracy Test Mode report. `wallTruth` is indexed by wall id; use nil
    /// for walls not measured.
    func accuracyCSV(spaceName: String, wallTruth: [Double?], area: Double?, ceiling: Double?) -> String? {
        let truths = wallTruth.map { $0 ?? -1 }
        return truths.withUnsafeBufferPointer { tp in
            takeString(mp_room_accuracy_csv(handle, spaceName, tp.baseAddress, Int32(truths.count),
                                            area ?? -1, ceiling ?? -1))
        }
    }

    static var coreVersion: String { String(cString: mp_version()) }
}
