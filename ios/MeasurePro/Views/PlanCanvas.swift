import SwiftUI

/// Maps plan coordinates (metres, y up) into a view rectangle (points, y down).
struct PlanTransform {
    let scale: CGFloat
    let minX: Double, minY: Double
    let origin: CGPoint
    let height: CGFloat

    init?(plan: PlanResult, size: CGSize, margin: CGFloat) {
        let pts = plan.walls.flatMap { [$0.start, $0.end] }.filter { $0.count >= 2 }
        guard !pts.isEmpty, size.width > 2 * margin, size.height > 2 * margin else { return nil }
        let xs = pts.map { $0[0] }, ys = pts.map { $0[1] }
        minX = xs.min()!
        minY = ys.min()!
        let w = CGFloat(max(xs.max()! - minX, 0.01)), h = CGFloat(max(ys.max()! - minY, 0.01))
        let s = min((size.width - 2 * margin) / w, (size.height - 2 * margin) / h)
        scale = s
        // Centre the drawing.
        origin = CGPoint(x: (size.width - w * s) / 2, y: (size.height - h * s) / 2)
        height = size.height
    }

    func point(_ p: [Double]) -> CGPoint {
        CGPoint(x: origin.x + CGFloat(p[0] - minX) * scale,
                y: height - origin.y - CGFloat(p[1] - minY) * scale)
    }

    /// Nearest wall to a tap, within 30 pt.
    func wall(at location: CGPoint, in plan: PlanResult) -> Int? {
        var best: (Int, CGFloat)?
        for w in plan.walls {
            let a = point(w.start), b = point(w.end)
            let d = distance(location, a, b)
            if d < 30 && (best == nil || d < best!.1) { best = (w.id, d) }
        }
        return best?.0
    }

    private func distance(_ p: CGPoint, _ a: CGPoint, _ b: CGPoint) -> CGFloat {
        let dx = b.x - a.x, dy = b.y - a.y
        let len2 = dx * dx + dy * dy
        var t = len2 > 0 ? ((p.x - a.x) * dx + (p.y - a.y) * dy) / len2 : 0
        t = min(1, max(0, t))
        let q = CGPoint(x: a.x + t * dx, y: a.y + t * dy)
        return hypot(p.x - q.x, p.y - q.y)
    }
}

/// Floor plan drawing: final walls green, weak walls red, doors brown,
/// windows blue, obstacles grey. Tap a wall to select it.
struct PlanCanvas: View {
    let plan: PlanResult
    var imperial: Bool = false
    var showLabels: Bool = true
    var selectedWall: Int? = nil
    var onTapWall: ((Int) -> Void)? = nil

    var body: some View {
        GeometryReader { geo in
            let tf = PlanTransform(plan: plan, size: geo.size, margin: showLabels ? 44 : 10)
            Canvas { ctx, _ in
                guard let tf else { return }
                // Floor fill.
                var floor = Path()
                for (i, w) in plan.walls.enumerated() {
                    if i == 0 { floor.move(to: tf.point(w.start)) } else { floor.addLine(to: tf.point(w.start)) }
                }
                floor.closeSubpath()
                ctx.fill(floor, with: .color(Color.gray.opacity(0.12)))

                for w in plan.walls {
                    var p = Path()
                    p.move(to: tf.point(w.start))
                    p.addLine(to: tf.point(w.end))
                    let color: Color = w.isFinal ? .green : .red
                    let width: CGFloat = (selectedWall == w.id) ? 8 : 4
                    ctx.stroke(p, with: .color(color), style: StrokeStyle(lineWidth: width, lineCap: .round))

                    // Openings along the wall.
                    let len = w.lengthM
                    if len > 0 {
                        for o in w.openings where o.type != "occluded" {
                            let a = lerp(w.start, w.end, o.offsetM / len)
                            let b = lerp(w.start, w.end, (o.offsetM + o.widthM) / len)
                            var op = Path()
                            op.move(to: tf.point(a))
                            op.addLine(to: tf.point(b))
                            ctx.stroke(op, with: .color(o.type == "door" ? .brown : .cyan),
                                       style: StrokeStyle(lineWidth: 6, lineCap: .butt))
                        }
                    }

                    if showLabels {
                        let mid = tf.point(lerp(w.start, w.end, 0.5))
                        // Push the label towards the room interior (left of a CCW edge).
                        let a = tf.point(w.start), b = tf.point(w.end)
                        let dx = b.x - a.x, dy = b.y - a.y
                        let n = max(hypot(dx, dy), 1)
                        let inward = CGPoint(x: dy / n, y: -dx / n)  // y is flipped on screen
                        let lp = CGPoint(x: mid.x + inward.x * 22, y: mid.y + inward.y * 22)
                        ctx.draw(Text("#\(w.id + 1)").font(.caption2.bold()).foregroundColor(.primary),
                                 at: CGPoint(x: lp.x, y: lp.y - 9))
                        ctx.draw(Text(Units.length(w.lengthM, imperial: imperial))
                                    .font(.caption2).foregroundColor(w.isFinal ? .green : .red),
                                 at: CGPoint(x: lp.x, y: lp.y + 6))
                    }
                }
                for ob in plan.obstacles where ob.count >= 3 {
                    var p = Path()
                    p.move(to: tf.point(ob[0]))
                    for v in ob.dropFirst() { p.addLine(to: tf.point(v)) }
                    p.closeSubpath()
                    ctx.fill(p, with: .color(.gray))
                }
            }
            .contentShape(Rectangle())
            .gesture(DragGesture(minimumDistance: 0).onEnded { value in
                guard let tf, let id = tf.wall(at: value.location, in: plan) else { return }
                onTapWall?(id)
            })
        }
    }

    private func lerp(_ a: [Double], _ b: [Double], _ t: Double) -> [Double] {
        [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]
    }
}
