# MeasurePro iOS app (Phase 2)

A SwiftUI app for LiDAR iPhones and iPads (tested target: iPhone 14 Pro Max). It captures raw LiDAR depth with ARKit and solves the plan with the shared C++ engine in `../core`, which reaches Swift through the C API in `../core/capi`. Everything runs offline, with no login and no network.

## Run it on the iPhone (Mac needed, about 15 minutes the first time)

1. **Install the tools** (once):
   ```
   xcode-select --install          # if Xcode command line tools are missing
   brew install xcodegen eigen      # https://brew.sh if brew is missing
   ```
   You also need **Xcode 16 or newer** from the App Store (the generated project uses the Xcode 16 format).
2. **Get the code:**
   ```
   git clone https://github.com/santoshdotai/souvenoguard.git
   cd souvenoguard
   git checkout claude/offline-indoor-measurement-ngz5dk
   cd ios
   xcodegen                         # creates MeasurePro.xcodeproj
   open MeasurePro.xcodeproj
   ```
3. **Signing:** in Xcode, click the **MeasurePro** target, open **Signing & Capabilities**, and under *Team* pick your Apple ID (a free "Personal Team" works). If Xcode says the bundle ID is taken, change `com.souveno.measurepro` to something unique, e.g. `com.souveno.measurepro.dev1`.
4. **iPhone:** plug in the iPhone 14 Pro Max, then on the phone go to *Settings → Privacy & Security → Developer Mode → On* and restart it.
5. In Xcode's top bar, pick the iPhone as the run destination and press **▶ Run**.
6. The first launch may be blocked. On the phone go to *Settings → General → VPN & Device Management*, trust your developer account, and launch again.
7. With a free Personal Team the app expires after 7 days. Press Run again to renew it. A paid account ($99/yr) removes this limit and enables TestFlight.

**If the build fails:** copy the red errors from Xcode's *Issue navigator* (⌘5), or the text of the *Report navigator* (⌘9), and send them over. The `ios` GitHub Action also compiles the app on every push, so most compile errors get fixed before you open Xcode.

## Testing a room (what to send back)

1. Create a project, tap **New scan**, and follow the on-screen tips. Walk slowly and see both ends of every wall.
2. After **Finish**, enter one laser or tape measurement of the longest wall.
3. Open **Accuracy test mode**, enter hand-measured lengths for every wall (plus area and ceiling if you have them), and use **Export CSV report**.
4. Send back the CSV, a screenshot of the result screen, and the exported **PDF** and **JSON**.

The CSVs from real rooms are the §8 validation data. They replace the placeholder error models, and until then no accuracy claim can be made.

## Layout

| folder | contents |
|---|---|
| `MeasurePro/App` | app entry, settings (units, confidence gate, verification rule) |
| `MeasurePro/Core` | Swift wrapper over the C API, JSON plan models, unit formatting, `RoomResult` |
| `MeasurePro/Scan` | `ScanController`: AR session, LiDAR depth → point cloud, speed/tracking/loop-closure hints, live plan preview |
| `MeasurePro/Views` | Home, project, device check, scan, verification, result (tap a wall), accuracy test, settings |
| `MeasurePro/Export` | PDF renderer and share sheet (DXF / SVG / JSON come from the engine) |
| `MeasurePro/Storage` | SQLite (projects, scans) and point-cloud files, all on device |

## Known limits of this first version

- **Not yet run on a device.** The engine is tested on Linux and CI compiles the app, but scanning behaviour on the iPhone is unverified.
- Live feedback uses the ARKit reconstruction mesh (surfaces seen so far) plus a mini-plan that turns walls green or red every few seconds. Colouring the walls directly in 3D is a later improvement.
- RoomPlan is not used for the numbers: it gives no uncertainty and forces rooms square. It can be added later as a cross-check.
- Glass walls cannot be measured yet (no LiDAR return). A "manual wall" entry is planned.
- Floor mode (zones and markers) is Phase 3. Android is Phase 4. Bluetooth laser auto-fill is Phase 5.
