import UIKit

/// A4 PDF: header, dimensioned plan (weak walls red), room values, wall
/// table with uncertainty and status, notes. Drawn with UIKit.
enum PDFExporter {
    static func make(result: RoomResult, projectName: String, imperial: Bool,
                     requireVerification: Bool) -> Data {
        let page = CGRect(x: 0, y: 0, width: 595, height: 842)  // A4 at 72 dpi
        let renderer = UIGraphicsPDFRenderer(bounds: page)
        let plan = result.plan
        return renderer.pdfData { ctx in
            ctx.beginPage()
            var y: CGFloat = 36
            draw("MeasurePro - \(projectName)", at: CGPoint(x: 36, y: y), font: .boldSystemFont(ofSize: 18))
            y += 26
            let status = result.statusString(requireVerification: requireVerification)
            let statusText = status == "final" ? "FINAL" : "NOT FINAL - some values need a rescan"
            draw("\(Date().formatted(date: .abbreviated, time: .shortened))  ·  \(statusText)",
                 at: CGPoint(x: 36, y: y), font: .systemFont(ofSize: 10),
                 color: status == "final" ? .systemGreen : .systemRed)
            y += 20

            // Plan.
            let planRect = CGRect(x: 36, y: y, width: page.width - 72, height: 380)
            if let tf = PlanTransform(plan: plan, size: planRect.size, margin: 40) {
                let g = ctx.cgContext
                g.saveGState()
                g.translateBy(x: planRect.minX, y: planRect.minY)
                for w in plan.walls {
                    let a = tf.point(w.start), b = tf.point(w.end)
                    g.setStrokeColor((w.isFinal ? UIColor.systemGreen : UIColor.systemRed).cgColor)
                    g.setLineWidth(3)
                    g.move(to: a)
                    g.addLine(to: b)
                    g.strokePath()
                    let len = w.lengthM
                    if len > 0 {
                        for o in w.openings where o.type != "occluded" {
                            let t0 = o.offsetM / len, t1 = (o.offsetM + o.widthM) / len
                            let pa = [w.start[0] + (w.end[0] - w.start[0]) * t0, w.start[1] + (w.end[1] - w.start[1]) * t0]
                            let pb = [w.start[0] + (w.end[0] - w.start[0]) * t1, w.start[1] + (w.end[1] - w.start[1]) * t1]
                            g.setStrokeColor((o.type == "door" ? UIColor.brown : UIColor.systemCyan).cgColor)
                            g.setLineWidth(5)
                            g.move(to: tf.point(pa))
                            g.addLine(to: tf.point(pb))
                            g.strokePath()
                        }
                    }
                    let dx = b.x - a.x, dy = b.y - a.y
                    let n = max(hypot(dx, dy), 1)
                    let mid = CGPoint(x: (a.x + b.x) / 2 + dy / n * 16, y: (a.y + b.y) / 2 - dx / n * 16)
                    let label = "#\(w.id + 1) \(Units.length(w.lengthM, imperial: imperial))"
                    draw(label, centeredAt: mid, font: .systemFont(ofSize: 8),
                         color: w.isFinal ? .darkGray : .systemRed)
                }
                for ob in plan.obstacles where ob.count >= 3 {
                    g.setFillColor(UIColor.gray.cgColor)
                    g.move(to: tf.point(ob[0]))
                    for v in ob.dropFirst() { g.addLine(to: tf.point(v)) }
                    g.closePath()
                    g.fillPath()
                }
                g.restoreGState()
            }
            y = planRect.maxY + 12

            // Room values.
            if let a = plan.area {
                let fin = result.areaIsFinal(requireVerification: requireVerification)
                draw("Area: \(Units.area(a.m2, imperial: imperial))  \(Units.areaSigma(a.sigmaM2, imperial: imperial))  \(fin ? "FINAL" : "NOT FINAL")",
                     at: CGPoint(x: 36, y: y), font: .boldSystemFont(ofSize: 11), color: fin ? .black : .systemRed)
                y += 16
            }
            if let c = plan.ceilingHeight {
                draw("Ceiling height: \(Units.length(c.m, imperial: imperial))  \(Units.sigma(c.sigmaM, imperial: imperial))  \(c.isFinal ? "FINAL" : "NOT FINAL")",
                     at: CGPoint(x: 36, y: y), font: .systemFont(ofSize: 11), color: c.isFinal ? .black : .systemRed)
                y += 16
            }
            if let v = result.verification {
                draw("Verified: wall #\(v.wallId + 1) measured \(Units.length(v.meters, imperial: imperial)) by \(v.method)",
                     at: CGPoint(x: 36, y: y), font: .systemFont(ofSize: 9), color: .darkGray)
                y += 14
            }
            y += 6

            // Wall table.
            draw("Wall      Length            ±1σ            Confidence    Status", at: CGPoint(x: 36, y: y),
                 font: .monospacedSystemFont(ofSize: 9, weight: .bold))
            y += 13
            for w in plan.walls {
                if y > page.height - 70 { break }
                let line = pad("#\(w.id + 1)", 9) + pad(Units.length(w.lengthM, imperial: imperial), 18)
                    + pad(Units.sigma(w.sigmaM, imperial: imperial), 15)
                    + pad(String(format: "%.2f%%", w.confidence * 100), 14) + (w.isFinal ? "FINAL" : "RESCAN")
                draw(line, at: CGPoint(x: 36, y: y), font: .monospacedSystemFont(ofSize: 9, weight: .regular),
                     color: w.isFinal ? .black : .systemRed)
                y += 12
            }
            y += 8
            for note in plan.warnings where y < page.height - 50 {
                draw("• " + note, at: CGPoint(x: 36, y: y), font: .systemFont(ofSize: 8), color: .darkGray)
                y += 11
            }
            draw("Tolerance: max(1% of span, 2 cm); area 1%. FINAL = confidence of being within tolerance ≥ required level. Generated offline by MeasurePro.",
                 at: CGPoint(x: 36, y: page.height - 30), font: .systemFont(ofSize: 7), color: .gray)
        }
    }

    private static func pad(_ s: String, _ n: Int) -> String {
        s.count >= n ? s + " " : s.padding(toLength: n, withPad: " ", startingAt: 0)
    }

    private static func draw(_ s: String, at p: CGPoint, font: UIFont, color: UIColor = .black) {
        (s as NSString).draw(at: p, withAttributes: [.font: font, .foregroundColor: color])
    }

    private static func draw(_ s: String, centeredAt p: CGPoint, font: UIFont, color: UIColor) {
        let attrs: [NSAttributedString.Key: Any] = [.font: font, .foregroundColor: color]
        let size = (s as NSString).size(withAttributes: attrs)
        (s as NSString).draw(at: CGPoint(x: p.x - size.width / 2, y: p.y - size.height / 2), withAttributes: attrs)
    }
}
