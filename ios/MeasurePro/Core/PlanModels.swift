import Foundation

/// Decoded plan JSON (schema measurepro.floorplan/1) produced by the core.
struct PlanResult: Decodable, Equatable {
    var ok: Bool
    var error: String?
    var status: String?
    var scale: ScaleInfo?
    var area: AreaInfo?
    var ceilingHeight: CeilingInfo?
    var walls: [WallInfo]
    var obstacles: [[[Double]]]
    var warnings: [String]

    enum CodingKeys: String, CodingKey {
        case ok, error, status, scale, area, walls, obstacles, warnings
        case ceilingHeight = "ceiling_height"
    }

    init(from decoder: Decoder) throws {
        let c = try decoder.container(keyedBy: CodingKeys.self)
        ok = try c.decode(Bool.self, forKey: .ok)
        error = try c.decodeIfPresent(String.self, forKey: .error)
        status = try c.decodeIfPresent(String.self, forKey: .status)
        scale = try c.decodeIfPresent(ScaleInfo.self, forKey: .scale)
        area = try c.decodeIfPresent(AreaInfo.self, forKey: .area)
        ceilingHeight = try c.decodeIfPresent(CeilingInfo.self, forKey: .ceilingHeight)
        walls = try c.decodeIfPresent([WallInfo].self, forKey: .walls) ?? []
        obstacles = try c.decodeIfPresent([[[Double]]].self, forKey: .obstacles) ?? []
        warnings = try c.decodeIfPresent([String].self, forKey: .warnings) ?? []
    }

    init(error: String) {
        ok = false
        self.error = error
        walls = []
        obstacles = []
        warnings = []
    }

    static func decode(_ json: String?) -> PlanResult {
        guard let json, let data = json.data(using: .utf8) else {
            return PlanResult(error: "The measurement engine returned nothing.")
        }
        do {
            return try JSONDecoder().decode(PlanResult.self, from: data)
        } catch {
            return PlanResult(error: "Could not read the engine result: \(error.localizedDescription)")
        }
    }

    var weakWalls: [WallInfo] { walls.filter { !$0.isFinal } }
}

struct ScaleInfo: Decodable, Equatable {
    var factor: Double
    var sigma: Double
}

struct AreaInfo: Decodable, Equatable {
    var m2: Double
    var sqft: Double
    var sigmaM2: Double
    var confidence: Double
    var isFinal: Bool

    enum CodingKeys: String, CodingKey {
        case m2, sqft, confidence
        case sigmaM2 = "sigma_m2"
        case isFinal = "final"
    }
}

struct CeilingInfo: Decodable, Equatable {
    var m: Double
    var sigmaM: Double
    var confidence: Double
    var isFinal: Bool

    enum CodingKeys: String, CodingKey {
        case m, confidence
        case sigmaM = "sigma_m"
        case isFinal = "final"
    }
}

struct OpeningInfo: Decodable, Equatable {
    var type: String      // door | window | occluded
    var offsetM: Double
    var widthM: Double
    var bottomM: Double
    var topM: Double

    enum CodingKeys: String, CodingKey {
        case type
        case offsetM = "offset_m"
        case widthM = "width_m"
        case bottomM = "bottom_m"
        case topM = "top_m"
    }
}

struct WallInfo: Decodable, Equatable, Identifiable {
    var id: Int
    var start: [Double]
    var end: [Double]
    var lengthM: Double
    var sigmaM: Double
    var confidence: Double
    var isFinal: Bool
    var coverage: Double
    var manhattanSnapped: Bool
    var cornerUnobserved: Bool
    var openings: [OpeningInfo]

    enum CodingKeys: String, CodingKey {
        case id, start, end, confidence, coverage, openings
        case lengthM = "length_m"
        case sigmaM = "sigma_m"
        case isFinal = "final"
        case manhattanSnapped = "manhattan_snapped"
        case cornerUnobserved = "corner_unobserved"
    }

    /// Plain-language reason a wall is not final.
    var weaknessReason: String? {
        if isFinal { return nil }
        if cornerUnobserved { return "A corner of this wall was not seen. Scan both ends of the wall." }
        if coverage < 0.4 { return "Only \(Int(coverage * 100))% of this wall was seen. Scan more of it." }
        return "Not enough certainty yet (\(String(format: "%.1f", confidence * 100))% < required). Scan it again slowly."
    }
}

/// The user's single verification measurement (SOP step 6).
struct Verification: Codable, Equatable {
    var wallId: Int
    var meters: Double
    var sigmaMeters: Double
    var method: String   // "laser" | "tape"
}
