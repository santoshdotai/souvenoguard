import SwiftUI

@main
struct MeasureProApp: App {
    @StateObject private var store = ProjectStore()
    @StateObject private var settings = AppSettings()

    var body: some Scene {
        WindowGroup {
            HomeView()
                .environmentObject(store)
                .environmentObject(settings)
        }
    }
}
