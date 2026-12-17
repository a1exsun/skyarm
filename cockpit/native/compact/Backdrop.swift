// Independent background. Only the supervisor's designated sibling may receive a yield.
import CoreGraphics

private struct BackdropState {
  private(set) var announced = false
  private(set) var confirmed = false
  private(set) var failed = false
  private var activated = false
  private var request = [UInt8]()
  private var requested = false
  private var lost = false

  mutating func resign() -> Bool {
    guard announced, !requested, !lost else { return false }
    lost = true
    return true
  }

  mutating func prepare() -> Bool {
    guard !activated, !failed, !confirmed, count == 0 else { return false }
    activated = true
    return true
  }

  static func eligible(_ pid: Int32, actual: Int32, alive: Bool, sibling: Bool, focused: Bool)
    -> Bool
  {
    pid > 1 && pid == actual && alive && sibling && focused
  }

  private var count = 0
  private static let stop = Array("stopped\n".utf8)

  mutating func announce(
    regular: Bool, active: Bool, key: Bool, visible: Bool,
    frame: CGRect, screen: CGRect, closeVisible: Bool
  ) -> Bool {
    guard activated, !announced, !failed, !confirmed, count == 0,
      regular, active, key, visible, !screen.isEmpty, frame == screen, closeVisible
    else { return false }
    announced = true
    return true
  }

  // A valid release is also final when the readiness deadline was missed.
  @discardableResult
  mutating func receive(_ byte: UInt8?) -> Int32? {
    guard !confirmed, !failed else { return nil }
    guard let byte else {
      failed = true
      return nil
    }
    if request.isEmpty && byte == Self.stop[count] {
      count += 1
      confirmed = count == Self.stop.count
      return nil
    }
    guard announced, !requested, count == 0, request.count <= 16 else {
      failed = true
      return nil
    }
    if byte != 10 {
      request.append(byte)
      return nil
    }
    let line = String(decoding: request, as: UTF8.self)
    request.removeAll()
    requested = true
    guard let pid = Int32(line.dropFirst(6)), pid > 1, line == "yield \(pid)" else {
      failed = true
      return nil
    }
    return lost ? nil : pid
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
      precondition(!ready(&initial, full))
      precondition(initial.prepare() && !initial.prepare())
      var valid = initial
      precondition(ready(&valid, full))
      for bad in ["yield 0", "yield 1", "yield +2", "yield 02", "yield 2147483648", "other 2"] {
        var trial = valid
        for byte in (bad + "\n").utf8 { precondition(trial.receive(byte) == nil) }
        precondition(trial.failed)
      }
      for missing in 0...4 {
        let ok = BackdropState.eligible(
          42, actual: missing == 1 ? 41 : 42,
          alive: missing != 2, sibling: missing != 3, focused: missing != 4)
        precondition(ok == (missing == 0))
      }
      precondition("yield 42\n".utf8.compactMap { valid.receive($0) } == [42])
      precondition(!valid.resign())
      var lost = initial
      precondition(!lost.resign() && ready(&lost, full))
      precondition(lost.resign() && !lost.resign())
      for byte in "yield 42\nstopped\n".utf8 { precondition(lost.receive(byte) == nil) }
      precondition(lost.confirmed)
      var duplicate = valid
      for byte in "yield 42\n".utf8 { precondition(duplicate.receive(byte) == nil) }
      precondition(duplicate.failed)
      for byte in "stopped\n".utf8 { valid.receive(byte) }
      precondition(valid.confirmed)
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
    private let prepareButton = NSButton(title: "准备 NERO 背景", target: nil, action: nil)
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
      prepareButton.target = self
      prepareButton.action = #selector(prepare)
      prepareButton.frame = NSRect(
        x: screen.visibleFrame.minX - screen.frame.minX + 20,
        y: closeButton.frame.minY, width: 180, height: 36)
      content.addSubview(prepareButton)
      window.makeKeyAndOrderFront(nil)
      window.display()
      send("prepared")
    }

    private func send(_ token: String) {
      do {
        try FileHandle.standardOutput.write(contentsOf: Data((token + "\n").utf8))
        Self.note(token + "_written")
      } catch { Self.note(token + "_write_failed") }
    }

    @objc private func prepare() {
      drain()
      guard state.prepare() else { return }
      prepareButton.isEnabled = false
      send("activating")
      if #available(macOS 14, *), !NSApp.isActive {
        Self.note("activate_requested")
        NSApp.activate()
      }
      observing = true
      checkReady()
    }

    @objc private func closeManually() { window.close() }

    private func handoff(_ pid: Int32) {
      guard #available(macOS 14, *), let own = Bundle.main.executableURL,
        let target = NSRunningApplication(processIdentifier: pid),
        let binary = target.executableURL, let screen = window.screen
      else { return send("inactive") }
      let expected = own.resolvingSymlinksInPath().deletingLastPathComponent()
        .appendingPathComponent("Host-Compact")
      let focused =
        NSApp.isActive && window.isKeyWindow && window.isVisible
        && window.occlusionState.contains(.visible) && window.frame == screen.frame
      guard
        BackdropState.eligible(
          pid, actual: target.processIdentifier, alive: !target.isTerminated,
          sibling: binary.path == expected.path
            && binary.resolvingSymlinksInPath().path == expected.path,
          focused: focused)
      else { return send("inactive") }
      NSApp.yieldActivation(to: target)
      send("yielded")
    }

    private func drain() {
      var byte: UInt8 = 0
      while !state.failed && !state.confirmed {
        let n = read(STDIN_FILENO, &byte, 1)
        if n < 0 && errno == EINTR { continue }
        if n < 0 && errno == EAGAIN { return }
        if let pid = state.receive(n == 1 ? byte : nil) { handoff(pid) }
      }
      input.cancel()
      if state.confirmed {
        Self.note("stopped_read")
        exitWithStatus(0)
      } else {
        Self.note("control_invalid_or_eof")
      }
    }

    func applicationDidResignActive(_ notification: Notification) {
      if state.resign() { send("inactive") }
    }
    func windowDidResignKey(_ notification: Notification) {
      if state.resign() { send("inactive") }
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
      prepareButton.removeFromSuperview()
      send("ready")
    }

    private func exitWithStatus(_ code: Int32) -> Never {
      Self.note("exit=\(code)")
      exit(code)
    }
    func windowWillClose(_ notification: Notification) { exitWithStatus(13) }
    func applicationWillTerminate(_ notification: Notification) { exitWithStatus(13) }
  }
#endif
