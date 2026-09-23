import Foundation

/// One solved room: the engine handle, the current plan and the
/// verification measurement. Used by the live scan flow and by saved scans.
final class RoomResult: ObservableObject {
    let solver: RoomSolver
    let cloud: PointCloud
    @Published private(set) var plan: PlanResult
    @Published private(set) var verification: Verification?

    private init(solver: RoomSolver, cloud: PointCloud, plan: PlanResult) {
        self.solver = solver
        self.cloud = cloud
        self.plan = plan
    }

    /// Runs the engine. Slow (up to a few seconds): call off the main thread.
    static func solve(cloud: PointCloud, options: RoomOptions, verification: Verification? = nil) -> RoomResult {
        let solver = RoomSolver(options: options)
        let plan = solver.build(cloud: cloud)
        let result = RoomResult(solver: solver, cloud: cloud, plan: plan)
        if plan.ok, let v = verification, plan.walls.contains(where: { $0.id == v.wallId }) {
            result.plan = solver.verify(wallId: v.wallId, measuredMeters: v.meters, sigmaMeters: v.sigmaMeters)
            result.verification = v
        }
        return result
    }

    func applyVerification(_ v: Verification) {
        plan = solver.verify(wallId: v.wallId, measuredMeters: v.meters, sigmaMeters: v.sigmaMeters)
        verification = v
    }

    /// Area is shown as final only with a verification measurement when the
    /// setting requires it (no tier passed the area gate without one, §4 of
    /// docs/PHYSICS_NOTES.md).
    func areaIsFinal(requireVerification: Bool) -> Bool {
        guard let a = plan.area, a.isFinal else { return false }
        return verification != nil || !requireVerification
    }

    func allFinal(requireVerification: Bool) -> Bool {
        guard plan.ok else { return false }
        let wallsOK = plan.walls.allSatisfy { $0.isFinal }
        let ceilingOK = plan.ceilingHeight?.isFinal ?? false
        return wallsOK && ceilingOK && areaIsFinal(requireVerification: requireVerification)
    }

    func statusString(requireVerification: Bool) -> String {
        if !plan.ok { return "failed" }
        return allFinal(requireVerification: requireVerification) ? "final" : "needs_rescan"
    }

    var planJSON: String { solver.export(.json, imperial: false, projectName: "") ?? "{}" }

    /// Longest wall: the default choice for the verification measurement.
    var longestWallId: Int? { plan.walls.max(by: { $0.lengthM < $1.lengthM })?.id }
}
