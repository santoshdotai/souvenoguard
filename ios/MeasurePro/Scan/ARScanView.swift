import RealityKit
import SwiftUI

/// Hosts the controller's ARView (camera feed + live reconstruction mesh).
struct ARScanView: UIViewRepresentable {
    let controller: ScanController

    func makeUIView(context: Context) -> ARView { controller.arView }
    func updateUIView(_ uiView: ARView, context: Context) {}
}
