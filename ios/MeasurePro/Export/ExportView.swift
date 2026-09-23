import SwiftUI
import UIKit

/// Wraps UIActivityViewController (share via AirDrop, WhatsApp, Files, mail…).
struct ShareSheet: UIViewControllerRepresentable {
    let items: [Any]
    func makeUIViewController(context: Context) -> UIActivityViewController {
        UIActivityViewController(activityItems: items, applicationActivities: nil)
    }
    func updateUIViewController(_ vc: UIActivityViewController, context: Context) {}
}

struct ShareItem: Identifiable {
    let id = UUID()
    let urls: [URL]
}

/// §2 step 10: export PDF / DXF / SVG / JSON. Files are written to a temp
/// folder and handed to the share sheet; nothing is uploaded.
struct ExportView: View {
    @ObservedObject var result: RoomResult
    let projectName: String
    @EnvironmentObject var settings: AppSettings
    @Environment(\.dismiss) private var dismiss
    @State private var share: ShareItem?
    @State private var error: String?

    var body: some View {
        NavigationStack {
            List {
                if !result.allFinal(requireVerification: settings.requireVerificationForArea) {
                    Section {
                        Text("Some values are NOT FINAL. They are marked as such in every export.")
                            .foregroundColor(.orange)
                    }
                }
                Section("Formats") {
                    exportButton("PDF (dimensioned plan)", "doc.richtext", ["pdf"])
                    exportButton("DXF (AutoCAD)", "square.grid.3x3", ["dxf"])
                    exportButton("SVG (drawing)", "photo", ["svg"])
                    exportButton("JSON (data + CamPlan block)", "curlybraces", ["json"])
                    exportButton("All formats", "square.stack.3d.up", ["pdf", "dxf", "svg", "json"])
                }
                if let error { Section { Text(error).foregroundColor(.red) } }
            }
            .navigationTitle("Export")
            .navigationBarTitleDisplayMode(.inline)
            .toolbar { ToolbarItem(placement: .cancellationAction) { Button("Close") { dismiss() } } }
            .sheet(item: $share) { item in ShareSheet(items: item.urls) }
        }
    }

    private func exportButton(_ title: String, _ icon: String, _ formats: [String]) -> some View {
        Button {
            do {
                let urls = try formats.map { try writeFile($0) }
                share = ShareItem(urls: urls)
            } catch {
                self.error = "Export failed: \(error.localizedDescription)"
            }
        } label: {
            Label(title, systemImage: icon)
        }
    }

    private func writeFile(_ format: String) throws -> URL {
        let dir = FileManager.default.temporaryDirectory.appendingPathComponent("export", isDirectory: true)
        try FileManager.default.createDirectory(at: dir, withIntermediateDirectories: true)
        let safe = projectName.components(separatedBy: CharacterSet.alphanumerics.inverted)
            .filter { !$0.isEmpty }.joined(separator: "_")
        let url = dir.appendingPathComponent("\(safe.isEmpty ? "plan" : safe).\(format)")
        let data: Data
        switch format {
        case "pdf":
            data = PDFExporter.make(result: result, projectName: projectName, imperial: settings.imperial,
                                    requireVerification: settings.requireVerificationForArea)
        case "dxf":
            data = Data((result.solver.export(.dxf, imperial: false, projectName: projectName) ?? "").utf8)
        case "svg":
            data = Data((result.solver.export(.svg, imperial: settings.imperial, projectName: projectName) ?? "").utf8)
        default:
            data = Data((result.solver.export(.json, imperial: false, projectName: projectName) ?? "").utf8)
        }
        try data.write(to: url, options: .atomic)
        return url
    }
}
