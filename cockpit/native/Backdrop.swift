// Independent local background. No WebKit or cross-application observation.
import CoreGraphics

private struct BackdropState {
  private(set) var announced = false
  private(set) var confirmed = false
  private(set) var failed = false
  private var count = 0
  private static let stop = Array("stopped\n".utf8)

  mutating func announce(
    regular: Bool, active: Bool, key: Bool, visible: Bool,
    frame: CGRect, screen: CGRect, closeVisible: Bool
  ) -> Bool {
    guard !announced, !failed, !confirmed, count == 0,
      regular, active, key, visible, !screen.isEmpty, frame == screen, closeVisible
    else { return false }
    announced = true
    return true
  }

  // A valid release is also final when the readiness deadline was missed.
  mutating func receive(_ byte: UInt8?) {
    guard !confirmed, !failed else { return }
    guard let byte, byte == Self.stop[count] else {
      failed = true
      return
    }
    count += 1
    confirmed = count == Self.stop.count
  }
}

#if BACKDROP_CHECKS
  @main
  struct BackdropChecks {
    static func main() {
      let full = CGRect(x: 0, y: 0, width: 1728, height: 1117)
      let inset = CGRect(x: 53, y: 0, width: 1675, height: 1083)
      func ready(_ state: inout BackdropState, _ frame: CGRect, missing: Int = 0) -> Bool {
        state.announce(
          regular: missing != 1, active: missing != 2, key: missing != 3,
          visible: missing != 4, frame: frame, screen: full, closeVisible: missing != 5)
      }
      var initial = BackdropState()
      for missing in 1...5 { precondition(!ready(&initial, full, missing: missing)) }
      precondition(!ready(&initial, inset))
      precondition(!ready(&initial, full.offsetBy(dx: 1, dy: 0)))
      let stop = Array("stopped\n".utf8)
      for afterReady in [false, true] {
        var state = initial
        if afterReady { precondition(ready(&state, full) && !ready(&state, full)) }
        for line in ["", "enable\n", "finish\n", "stopped", "stopped\r\n", "x\n"] {
          var invalid = state
          for byte in line.utf8 { invalid.receive(byte) }
          invalid.receive(nil)
          for byte in stop { invalid.receive(byte) }
          precondition(invalid.failed && !invalid.confirmed && !ready(&invalid, full))
        }
        for byte in stop.dropLast() {
          state.receive(byte)
          precondition(!state.confirmed && !ready(&state, full))
        }
        state.receive(stop.last)
        precondition(state.confirmed && !ready(&state, full) && state.announced == afterReady)
      }
      print("Backdrop protocol checks passed")
    }
  }
#else
  import AppKit

  private final class BackgroundWindow: NSWindow {
    override var canBecomeKey: Bool { true }
    override var canBecomeMain: Bool { true }
  }

  @main @MainActor
  private final class Backdrop: NSObject, NSApplicationDelegate, NSWindowDelegate {
    private var state = BackdropState()
    private let window = BackgroundWindow(
      contentRect: .zero, styleMask: .borderless,
      backing: .buffered, defer: true)
    private let closeButton = NSButton(title: "关闭背景", target: nil, action: nil)
    private let input = DispatchSource.makeReadSource(fileDescriptor: STDIN_FILENO, queue: .main)
    private var observing = false
    private var samples = 0

    private static func note(_ message: String) {
      let line = "\(clock_gettime_nsec_np(CLOCK_UPTIME_RAW)) \(message)\n"
      try? FileHandle.standardError.write(contentsOf: Data(line.utf8))
    }

    static func main() {
      guard #available(macOS 14, *), CommandLine.arguments.count == 1 else { exit(2) }
      for fd in [STDIN_FILENO, STDOUT_FILENO] {
        var info = stat()
        guard fstat(fd, &info) == 0, info.st_mode & S_IFMT == S_IFIFO else { exit(2) }
      }
      let flags = fcntl(STDIN_FILENO, F_GETFL)
      guard flags >= 0, fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK) == 0,
        fcntl(STDOUT_FILENO, F_SETNOSIGPIPE, 1) == 0
      else { exit(2) }
      let app = NSApplication.shared
      let initial = app.activationPolicy()
      let result = initial == .regular ? "skipped" : String(app.setActivationPolicy(.regular))
      note(
        "initial=\(initial.rawValue) setter=\(result) effective=\(app.activationPolicy().rawValue)")
      let backdrop = Backdrop()
      app.delegate = backdrop
      withExtendedLifetime(backdrop) { app.run() }
    }

    func applicationDidFinishLaunching(_ notification: Notification) {
      guard let screen = NSScreen.main, let content = window.contentView else { exit(2) }
      window.isReleasedWhenClosed = false
      window.delegate = self
      input.setEventHandler { [self] in drain() }
      input.resume()
      Self.note("control_listening")
      drain()
      window.isMovable = false
      window.isOpaque = true
      window.backgroundColor = .black
      window.setFrame(screen.frame, display: false)
      closeButton.target = self
      closeButton.action = #selector(closeManually)
      closeButton.frame = NSRect(
        x: screen.visibleFrame.maxX - screen.frame.minX - 132,
        y: screen.visibleFrame.maxY - screen.frame.minY - 56, width: 112, height: 36)
      content.addSubview(closeButton)
      window.makeKeyAndOrderFront(nil)
      window.display()
      if #available(macOS 14, *), !NSApp.isActive {
        Self.note("activate_requested")
        NSApp.activate()
      }
      observing = true
      checkReady()
    }

    @objc private func closeManually() { window.close() }

    private func drain() {
      var byte: UInt8 = 0
      while !state.failed && !state.confirmed {
        let n = read(STDIN_FILENO, &byte, 1)
        if n < 0 && errno == EINTR { continue }
        if n < 0 && errno == EAGAIN { return }
        state.receive(n == 1 ? byte : nil)
      }
      input.cancel()
      if state.confirmed {
        Self.note("stopped_read")
        exitWithStatus(0)
      } else {
        Self.note("control_invalid_or_eof")
      }
    }

    func applicationDidBecomeActive(_ notification: Notification) { checkReady() }
    func windowDidBecomeKey(_ notification: Notification) { checkReady() }
    func windowDidChangeOcclusionState(_ notification: Notification) { checkReady() }
    func windowDidChangeScreen(_ notification: Notification) { checkReady() }

    private func checkReady() {
      guard observing, !state.announced, !state.failed else { return }
      drain()
      guard let screen = window.screen else {
        if samples < 32 {
          samples += 1
          Self.note("screen_unavailable")
        }
        return
      }
      let regular = NSApp.activationPolicy() == .regular
      let active = NSApp.isActive
      let key = window.isKeyWindow
      let visible = window.isVisible && window.occlusionState.contains(.visible)
      let closeVisible = screen.visibleFrame.contains(window.convertToScreen(closeButton.frame))
      if samples < 32 {
        samples += 1
        Self.note(
          "regular=\(regular) active=\(active) key=\(key) visible=\(visible) full=\(window.frame == screen.frame) close=\(closeVisible)"
        )
      }
      guard
        state.announce(
          regular: regular, active: active, key: key, visible: visible,
          frame: window.frame, screen: screen.frame, closeVisible: closeVisible)
      else { return }
      do {
        try FileHandle.standardOutput.write(contentsOf: Data("ready\n".utf8))
        Self.note("ready_written")
      } catch { Self.note("ready_write_failed") }
    }

    private func exitWithStatus(_ code: Int32) -> Never {
      Self.note("exit=\(code)")
      exit(code)
    }
    func windowWillClose(_ notification: Notification) { exitWithStatus(13) }
    func applicationWillTerminate(_ notification: Notification) { exitWithStatus(13) }
  }
#endif
