import Foundation

/// User settings, persisted in UserDefaults.
final class AppSettings: ObservableObject {
    private let defaults = UserDefaults.standard

    /// Show feet/inches instead of metres.
    @Published var imperial: Bool { didSet { defaults.set(imperial, forKey: "imperial") } }

    /// Confidence a value needs before it is shown as final. 0.999 is the
    /// recommended default (see docs/PHYSICS_NOTES.md §1); 0.99 is the spec minimum.
    @Published var requiredConfidence: Double { didSet { defaults.set(requiredConfidence, forKey: "requiredConfidence") } }

    /// Area is never final without the verification measurement.
    @Published var requireVerificationForArea: Bool {
        didSet { defaults.set(requireVerificationForArea, forKey: "requireVerificationForArea") }
    }

    /// Laser meter accuracy (m), used as the verification sigma.
    @Published var laserSigma: Double { didSet { defaults.set(laserSigma, forKey: "laserSigma") } }

    init() {
        defaults.register(defaults: [
            "imperial": false,
            "requiredConfidence": 0.999,
            "requireVerificationForArea": true,
            "laserSigma": 0.0015,
        ])
        imperial = defaults.bool(forKey: "imperial")
        requiredConfidence = defaults.double(forKey: "requiredConfidence")
        requireVerificationForArea = defaults.bool(forKey: "requireVerificationForArea")
        laserSigma = defaults.double(forKey: "laserSigma")
    }

    var roomOptions: RoomOptions {
        RoomOptions(tier: 0, requiredConfidence: requiredConfidence, sigmaInflation: 1.0)
    }
}
