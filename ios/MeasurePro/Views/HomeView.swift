import SwiftUI

/// Home: list of projects.
struct HomeView: View {
    @EnvironmentObject var store: ProjectStore
    @EnvironmentObject var settings: AppSettings
    @State private var showNew = false
    @State private var showSettings = false

    var body: some View {
        NavigationStack {
            List {
                if store.projects.isEmpty {
                    VStack(alignment: .leading, spacing: 8) {
                        Text("No projects yet").font(.headline)
                        Text("Tap + to measure your first room. Everything stays on this phone.")
                            .font(.subheadline).foregroundColor(.secondary)
                    }
                    .padding(.vertical, 8)
                }
                ForEach(store.projects) { p in
                    NavigationLink(value: p) {
                        VStack(alignment: .leading, spacing: 4) {
                            Text(p.name).font(.headline)
                            Text("\(p.kind == "room" ? "Room" : "Floor") · \(p.created.formatted(date: .abbreviated, time: .shortened))")
                                .font(.caption).foregroundColor(.secondary)
                        }
                    }
                }
                .onDelete { idx in
                    let doomed = idx.map { store.projects[$0] }
                    for p in doomed { store.deleteProject(p) }
                }
            }
            .navigationTitle("MeasurePro")
            .navigationDestination(for: Project.self) { p in
                ProjectView(project: p)
            }
            .toolbar {
                ToolbarItem(placement: .navigationBarLeading) {
                    Button { showSettings = true } label: { Image(systemName: "gearshape") }
                }
                ToolbarItem(placement: .navigationBarTrailing) {
                    Button { showNew = true } label: { Image(systemName: "plus") }
                }
            }
            .sheet(isPresented: $showNew) {
                NewProjectView().environmentObject(store).environmentObject(settings)
            }
            .sheet(isPresented: $showSettings) {
                SettingsView().environmentObject(settings)
            }
        }
    }
}

/// New Project: name + Room/Floor (§2 step 1).
struct NewProjectView: View {
    @EnvironmentObject var store: ProjectStore
    @Environment(\.dismiss) private var dismiss
    @State private var name = ""
    @State private var kind = "room"

    var body: some View {
        NavigationStack {
            Form {
                Section("Project") {
                    TextField("Name (e.g. Flat 3B - Living room)", text: $name)
                    Picker("Type", selection: $kind) {
                        Text("Room").tag("room")
                        Text("Floor").tag("floor")
                    }
                    .pickerStyle(.segmented)
                }
                if kind == "floor" {
                    Section {
                        Text("Floor mode (zones, markers, up to 1 lakh sq ft) arrives in Phase 3. For now you can measure the rooms of a floor one by one.")
                            .font(.footnote).foregroundColor(.secondary)
                    }
                }
            }
            .navigationTitle("New Project")
            .navigationBarTitleDisplayMode(.inline)
            .toolbar {
                ToolbarItem(placement: .cancellationAction) { Button("Cancel") { dismiss() } }
                ToolbarItem(placement: .confirmationAction) {
                    Button("Create") {
                        let n = name.trimmingCharacters(in: .whitespaces)
                        store.createProject(name: n.isEmpty ? "Untitled" : n, kind: kind)
                        dismiss()
                    }
                }
            }
        }
    }
}
