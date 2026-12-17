// station.py --window or the segmented runner starts this helper. EOF on the private pipe means the local batch ended.
import AppKit
import Foundation

let args = CommandLine.arguments
let segmented = args.count == 3 && args.last == "--segments"
guard args.count == 2 || segmented, let port = UInt16(args[1]), port > 0 else { exit(2) }
let chrome = URL(fileURLWithPath: "/Applications/Google Chrome.app")
let output = URL(fileURLWithPath: #filePath).deletingLastPathComponent().appendingPathComponent(
  "out")
let profile = output.appendingPathComponent("skyarm-\(UUID().uuidString)")
let suffix = segmented ? "" : "#single"
let config = NSWorkspace.OpenConfiguration()
config.createsNewApplicationInstance = true
config.activates = false
config.addsToRecentItems = false
config.environment = ProcessInfo.processInfo.environment.merging(["TMPDIR": profile.path + "/"]) {
  _, new in new
}
config.arguments = [
  "--user-data-dir=\(profile.path)", "--no-first-run", "--no-default-browser-check",
  "--disable-quic", "--disable-background-mode", "--disable-sync", "--disable-extensions",
  "--disable-background-networking",
  "--proxy-server=http://127.0.0.1:1", "--proxy-bypass-list=<-loopback>;127.0.0.1:\(port)",
  "--start-fullscreen", "--app=http://127.0.0.1:\(port)/\(suffix)",
]
if ProcessInfo.processInfo.environment["SKYARM_WINDOW_DRY_RUN"] == "1" {
  print(config.arguments)
  exit(0)
}
try FileManager.default.createDirectory(at: output, withIntermediateDirectories: true)
try FileManager.default.createDirectory(
  at: profile, withIntermediateDirectories: false,
  attributes: [.posixPermissions: 0o700])
// Bind cleanup to the directory just created. lstat never follows a replacement link.
var created = stat()
guard lstat(profile.path, &created) == 0, created.st_mode & S_IFMT == S_IFDIR else {
  exit(1)
}
func cleanup(_ status: Int32) -> Never {
  // Chrome helpers can still be finishing file writes after the main app exits.
  for attempt in 0...8 {
    Thread.sleep(forTimeInterval: 0.15)
    var current = stat()
    if lstat(profile.path, &current) != 0 {
      if errno == ENOENT { exit(status) }
      break
    }
    guard attempt < 8, current.st_mode & S_IFMT == S_IFDIR, current.st_dev == created.st_dev,
      current.st_ino == created.st_ino
    else { break }
    // FileManager removes contained symlinks themselves, never their targets.
    do {
      try FileManager.default.removeItem(at: profile)
    } catch {
      continue
    }
  }
  FileHandle.standardError.write(
    Data("Isolated profile cleanup incomplete: \(profile.path)\n".utf8))
  exit(1)
}
NSWorkspace.shared.openApplication(at: chrome, configuration: config) { app, error in
  guard let app = app else {
    print("Chrome launch failed", error as Any)
    cleanup(1)
  }
  // Watch only the fresh instance returned by Launch Services.
  Timer.scheduledTimer(withTimeInterval: 0.25, repeats: true) { _ in
    if app.isTerminated {
      cleanup(0)
    }
  }
  DispatchQueue.global().async {
    _ = FileHandle.standardInput.readDataToEndOfFile()
    DispatchQueue.main.async {
      if !app.isTerminated { app.terminate() }
      DispatchQueue.main.asyncAfter(deadline: .now() + 4) {
        if !app.isTerminated { app.forceTerminate() }
      }
      DispatchQueue.main.asyncAfter(deadline: .now() + 8) {
        if app.isTerminated { cleanup(0) }
        FileHandle.standardError.write(
          Data("Isolated Chrome still running: \(profile.path)\n".utf8))
        exit(1)
      }
    }
  }
}
RunLoop.main.run()
