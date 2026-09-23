import Foundation

/// Length/area formatting in metric or imperial (feet-inches to 1/8").
enum Units {
    static let feetPerMeter = 3.280839895013123
    static let sqftPerM2 = 10.763910416709722

    static func length(_ m: Double, imperial: Bool) -> String {
        imperial ? feetInches(m) : String(format: "%.2f m", m)
    }

    /// Uncertainty: "±0.8 cm" or "±5/16 in".
    static func sigma(_ m: Double, imperial: Bool) -> String {
        if !imperial { return String(format: "±%.1f cm", m * 100) }
        let inches = m * 39.37007874015748
        if inches >= 1 { return String(format: "±%.1f in", inches) }
        let eighths = max(1, Int((inches * 8).rounded()))
        return "±" + fraction(eighths) + " in"
    }

    static func area(_ m2: Double, imperial: Bool) -> String {
        let metric = String(format: "%.2f m²", m2)
        let ft = String(format: "%.1f sq ft", m2 * sqftPerM2)
        return imperial ? "\(ft) (\(metric))" : "\(metric) (\(ft))"
    }

    static func areaSigma(_ m2: Double, imperial: Bool) -> String {
        imperial ? String(format: "±%.1f sq ft", m2 * sqftPerM2) : String(format: "±%.2f m²", m2)
    }

    static func feetInches(_ m: Double) -> String {
        let totalEighths = Int((m * 39.37007874015748 * 8).rounded())
        let feet = totalEighths / (12 * 8)
        let remEighths = totalEighths - feet * 12 * 8
        let inches = remEighths / 8
        let eighths = remEighths % 8
        var s = "\(feet)' \(inches)"
        if eighths > 0 { s += " " + fraction(eighths) }
        return s + "\""
    }

    private static func fraction(_ eighths: Int) -> String {
        var n = eighths, d = 8
        while n % 2 == 0 && d > 1 { n /= 2; d /= 2 }
        return d == 1 ? "\(n)" : "\(n)/\(d)"
    }

    /// Parses user input to metres. Metric: "4.213" (m). Imperial: feet and
    /// inches fields, inches may be decimal.
    static func meters(metricText: String) -> Double? {
        let t = metricText.replacingOccurrences(of: ",", with: ".").trimmingCharacters(in: .whitespaces)
        guard let v = Double(t), v > 0 else { return nil }
        return v
    }

    static func meters(feetText: String, inchesText: String) -> Double? {
        let f = Double(feetText.trimmingCharacters(in: .whitespaces)) ?? 0
        let i = Double(inchesText.replacingOccurrences(of: ",", with: ".").trimmingCharacters(in: .whitespaces)) ?? 0
        let total = f * 12 + i
        guard total > 0 else { return nil }
        return total * 0.0254
    }
}
