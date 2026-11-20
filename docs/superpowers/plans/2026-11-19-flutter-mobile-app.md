# Max_robot Flutter Mobile App Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build the standalone `Max_robot` Flutter mobile application (`mobile_app/`) with custom `Max_robot` launcher icons, low-overhead 2D `zlib_u8_b64` occupancy grid rendering, virtual joystick teleop, waypoint/home recording, and patrol/return-home/e-stop task controls wired 1:1 to the RDK X5 `:8765` WebSocket command-code gateway.

**Architecture:** Use pure Flutter 3 / Dart 3 (`ChangeNotifier` + `CustomPainter` + `dart:io` `WebSocket` & `zlib`) with zero external native plugin dependencies so APK builds succeed cleanly anywhere. Render occupancy grids once per map update into an RGBA `ui.Image` texture while keeping 4Hz robot pose & waypoint overlays on a fast vector canvas layer. Validate protocol/codec parity and icon/AndroidManifest assets via automated contract tests.

**Tech Stack:** Flutter 3 / Dart 3 (`material`, `dart:io`, `dart:convert`, `dart:typed_data`, `dart:ui`), Android Gradle (Kotlin DSL / Groovy compatible template), Python contract parity test (`pytest`).

**Spec:** `docs/superpowers/specs/2026-11-19-flutter-mobile-app-design.md`

## Global Constraints

- **App branding:** App display name MUST be `Max_robot`; launcher icons (`mipmap-mdpi` through `mipmap-xxxhdpi` and `assets/icon/max_robot_icon.png`) MUST depict the custom `Max_robot` emblem.
- **Android LAN permissions:** `AndroidManifest.xml` MUST declare `android.permission.INTERNET` and `android:usesCleartextTraffic="true"`.
- **Wire parity with RDK X5:** Every `Cmd` integer (`100`, `1001`..`1006`, `2001`, `3000`..`3006`, `4001`..`4006`, `9001`..`9002`) and `SysState` string in `mobile_app/lib/models/protocol.dart` MUST match `ros_ws/src/remote/robot_remote/robot_remote/protocol.py` verbatim.
- **Git commits:** Do NOT run `git commit` unless explicitly requested by the user.

---

### Task 1: Project Scaffolding, Android Manifest & Custom `Max_robot` Icon Assets

**Files:**
- Create: `mobile_app/pubspec.yaml`
- Create: `mobile_app/analysis_options.yaml`
- Create: `mobile_app/android/settings.gradle`
- Create: `mobile_app/android/build.gradle`
- Create: `mobile_app/android/gradle.properties`
- Create: `mobile_app/android/app/build.gradle`
- Create: `mobile_app/android/app/src/main/AndroidManifest.xml`
- Create: `mobile_app/android/app/src/main/kotlin/com/maxrobot/app/MainActivity.kt`
- Create: `tools/gen_max_robot_icons.py` (deterministic vector-raster generator for crisp `Max_robot` PNG icons across `48/72/96/144/192/512` px)
- Create: `ros_ws/src/remote/robot_remote/test/test_flutter_contract_sync.py`

- [ ] **Step 1: Write failing contract test checking Android manifest, icons, and Dart protocol parity**
- [ ] **Step 2: Run `pytest` to verify RED**
- [ ] **Step 3: Create Flutter Android scaffolding and generate `Max_robot` PNG icons**

---

### Task 2: Dart Protocol Models, `zlib_u8_b64` Grid Decoder & WebSocket Client

**Files:**
- Create: `mobile_app/lib/models/protocol.dart`
- Create: `mobile_app/lib/models/grid_decoder.dart`
- Create: `mobile_app/lib/services/gateway_client.dart`

- [ ] **Step 1: Implement `protocol.dart` matching all 22 command codes, 9 `SysState` values, `RobotStatus`, `MapData`, `WayPoint`, `PatrolRoute`, and `TaskProgress`**
- [ ] **Step 2: Implement `grid_decoder.dart` (`zlib.decode(base64Decode(...))` -> Y-flipped RGBA buffer + `ui.decodeImageFromPixels` helper + world<->pixel transforms)**
- [ ] **Step 3: Implement `gateway_client.dart` (`WebSocket.connect`, pending `req_id` `Completer` table with timeouts, silent fast-path `sendTeleop(vx, wz)`, auto-reconnect)**

---

### Task 3: `RobotController` State Manager & Interactive UI Screens/Widgets

**Files:**
- Create: `mobile_app/lib/state/robot_controller.dart`
- Create: `mobile_app/lib/ui/widgets/map_canvas.dart`
- Create: `mobile_app/lib/ui/widgets/virtual_joystick.dart`
- Create: `mobile_app/lib/ui/widgets/mapping_panel.dart`
- Create: `mobile_app/lib/ui/widgets/navigation_panel.dart`
- Create: `mobile_app/lib/ui/home_screen.dart`
- Create: `mobile_app/lib/main.dart`
- Create: `mobile_app/test/protocol_and_grid_test.dart`
- Create: `mobile_app/test/controller_test.dart`
- Create: `mobile_app/README.md`

- [ ] **Step 1: Implement `RobotController` (`15Hz` joystick timer, auto zero-stop on release, command helpers, snackbar/event stream)**
- [ ] **Step 2: Implement `MapCanvas`, `VirtualJoystick`, `MappingPanel`, `NavigationPanel`, `HomeScreen`, and `main.dart`**
- [ ] **Step 3: Write Flutter `flutter_test` suites (`protocol_and_grid_test.dart`, `controller_test.dart`) and `README.md`**
- [ ] **Step 4: Run `test_flutter_contract_sync.py` + full backend regression suite to verify 100% GREEN**
