import AppKit
import WebKit

// The supervisor sends the first registration only after the backdrop yielded.
private struct Preparation {
  let deadline: Int64
  private(set) var admitted = false
  init(deadline: Int64) { self.deadline = deadline }

  func hidden(prohibited: Bool, active: Bool, hasStation: Bool, now: Int64) -> Bool {
    !admitted && prohibited && !active && !hasStation && now < deadline
  }

  mutating func register(
    _ line: String, prohibited: Bool, active: Bool, hasStation: Bool, now: Int64
  ) -> Audit? {
    var audit: Audit?
    guard hidden(prohibited: prohibited, active: active, hasStation: hasStation, now: now),
      Supervision.accept(line, audit: &audit, ready: false, now: now) == .open
    else { return nil }
    admitted = true
    return audit
  }
}

#if HOST_CHECKS
  @main
  struct Checks {
    static func main() {
      let single = [
        "aaaaaaaaaaaaaaaa bbbbbbbbbbbbbbbb 1 500",
        "d238e916928a0fd78e951fc38335fc359cd85eed65c78e9749432b140b874217",
        String(repeating: "c", count: 64),
      ].joined(separator: " ")
      for fault in 0...6 {
        var state = Preparation(deadline: 10)
        let audit = state.register(
          fault == 4 ? "takeover" : single, prohibited: fault != 1,
          active: fault == 2, hasStation: fault == 3, now: fault == 5 ? 10 : (fault == 6 ? 1 : 2))
        precondition((audit != nil) == (fault == 0) && state.admitted == (fault == 0))
        if state.admitted {
          precondition(
            state.register(single, prohibited: true, active: false, hasStation: false, now: 3)
              == nil)
        }
      }
      print("Host preparation checks passed")
    }
  }
#else
  private func now() -> Int64 {
    Int64(clock_gettime_nsec_np(CLOCK_UPTIME_RAW))
  }

  private final class Station: NSWindow {
    var audit: Audit?
    var ready = false
    var onFailure: (() -> Void)?

    func endCapture() {
      audit?.stop()
      onFailure?()
    }
    override func sendEvent(_ event: NSEvent) {
      defer { super.sendEvent(event) }
      guard event.type == .leftMouseDown || event.type == .leftMouseUp, event.window === self,
        let view = contentView as? WKWebView
      else { return }
      guard ready, isKeyWindow, audit?.stopped == false else {
        onFailure?()
        return
      }
      let received = now()
      let p = view.convert(event.locationInWindow, from: nil)
      let b = view.bounds
      guard view.visibleRect.contains(p),
        let point = Audit.point(
          p.x - b.minX, view.isFlipped ? p.y - b.minY : b.maxY - p.y, b.width, b.height)
      else {
        if audit?.edges.last?.down == true { endCapture() }
        return
      }
      audit?.receive(
        down: event.type == .leftMouseDown, ns: received, point: point,
        width: b.width, height: b.height)
      if audit?.stopped == true { onFailure?() }
    }
  }

  @main @MainActor
  private final class Host: NSObject, NSApplicationDelegate, NSWindowDelegate {
    private var focus = HostFocus()
    private var preparation = Preparation(deadline: now() + 30_000_000_000)
    private var deadline: Int64 = 0
    private let panel: Panel
    private lazy var browser = PanelBrowser(panel)
    private var station: Station?
    init(_ panel: Panel) { self.panel = panel }

    static func main() {
      let args = CommandLine.arguments
      guard #available(macOS 27.0, *), args.count == 4, args[2] == "--audit",
        args[3] == "--supervised",
        let panel = Panel(args[1])
      else { exit(2) }
      var input = stat()
      var output = stat()
      guard fstat(STDIN_FILENO, &input) == 0, input.st_mode & S_IFMT == S_IFIFO,
        fstat(STDOUT_FILENO, &output) == 0, output.st_mode & S_IFMT == S_IFREG,
        output.st_size == 0, output.st_nlink == 1, output.st_mode & 0o777 == 0o600
      else { exit(13) }

      let app = NSApplication.shared
      guard app.activationPolicy() == .prohibited, !app.isActive else { exit(13) }
      let host = Host(panel)
      app.delegate = host
      withExtendedLifetime(host) { app.run() }
    }

    private func listen() {
      var info = stat()
      guard fstat(STDIN_FILENO, &info) == 0, info.st_mode & S_IFMT == S_IFIFO else { return }
      DispatchQueue.global(qos: .utility).async { [self] in
        var line = [UInt8]()
        var byte: UInt8 = 0
        var remaining = 31
        while remaining > 0 && read(STDIN_FILENO, &byte, 1) == 1 {
          if byte == 10 {
            let value = String(decoding: line, as: UTF8.self)
            DispatchQueue.main.async { self.control(value) }
            line.removeAll()
            remaining -= 1
          } else if line.count < 2304 && (32...126).contains(byte) {
            line.append(byte)
          } else {
            break
          }
        }
        DispatchQueue.main.async { self.seal(false) }
      }
    }

    func applicationDidFinishLaunching(_ notification: Notification) {
      guard
        preparation.hidden(
          prohibited: NSApp.activationPolicy() == .prohibited, active: NSApp.isActive,
          hasStation: station != nil, now: now())
      else { seal(false) }
      do { try FileHandle.standardError.write(contentsOf: Data("prepared\n".utf8)) } catch {
        seal(false)
      }
      listen()
      DispatchQueue.main.asyncAfter(
        deadline: .now() + .nanoseconds(Int(max(0, preparation.deadline - now())))
      ) { [self] in
        if station?.ready != true { seal(false) }
      }
    }

    private func control(_ line: String) {
      let instant = now()
      if let station {
        seal(
          Supervision.accept(line, audit: &station.audit, ready: station.ready, now: instant)
            == .finish)
      }
      guard #available(macOS 14, *),
        let audit = preparation.register(
          line, prohibited: NSApp.activationPolicy() == .prohibited,
          active: NSApp.isActive, hasStation: station != nil, now: instant)
      else { seal(false) }
      let expires = audit.registration.expiresNS
      deadline = min(preparation.deadline, expires)
      NSApp.setActivationPolicy(.regular)
      guard NSApp.activationPolicy() == .regular, now() < deadline else { seal(false) }
      let station = Station(
        contentRect: NSRect(x: 0, y: 0, width: 1200, height: 800),
        styleMask: [.titled, .closable, .resizable], backing: .buffered, defer: true)
      self.station = station
      station.audit = audit
      station.onFailure = { [self] in seal(false) }
      DispatchQueue.main.asyncAfter(deadline: .now() + .nanoseconds(Int(max(0, expires - now())))) {
        [self] in seal(false)
      }
      station.isReleasedWhenClosed = false
      station.delegate = self
      station.title = "NERO · 等待前台 · unverified"
      station.center()
      station.makeKeyAndOrderFront(nil)
      if !NSApp.isActive { NSApp.activate() }
      checkFocus()

    }

    private func seal(_ success: Bool) -> Never {
      guard let station else { exit(13) }
      station.ready = false
      station.ignoresMouseEvents = true
      if !success { station.audit?.stop() }
      guard let audit = station.audit, var data = try? JSONEncoder().encode(audit) else { exit(13) }
      data.append(10)
      do {
        try FileHandle.standardOutput.write(contentsOf: data)
        try FileHandle.standardOutput.synchronize()
      } catch { exit(13) }
      exit(success ? 0 : 13)
    }

    private var visible: Bool {
      guard let station else { return false }
      return station.isVisible && station.occlusionState.contains(.visible)
    }

    private func checkFocus() {
      guard let station, !station.ready else { return }
      switch focus.check(
        active: NSApp.isActive, key: station.isKeyWindow, visible: visible,
        expired: now() >= deadline)
      {
      case .wait: return
      case .load: open()
      case .abort: seal(false)
      }
    }

    func applicationDidBecomeActive(_ notification: Notification) {
      guard preparation.admitted else { seal(false) }
      checkFocus()
    }
    func windowDidBecomeKey(_ notification: Notification) { checkFocus() }
    func windowDidChangeOcclusionState(_ notification: Notification) { checkFocus() }
    func applicationDidResignActive(_ notification: Notification) { seal(false) }

    private func verifyFocus() {
      guard let station, focus.admitted, NSApp.isActive, station.isKeyWindow, visible,
        now() < deadline
      else { seal(false) }
    }

    private func open() {
      guard let station else { seal(false) }
      browser.failed = { [self] in seal(false) }
      browser.finished = { [self] in
        verifyFocus()
        station.ready = true
      }
      browser.invalidated = { station.endCapture() }
      browser.open(frame: .zero) { [self] view in
        station.title = "NERO · 合成复看 · unverified"
        station.contentView = view
        verifyFocus()
      }
    }

    func windowDidResignKey(_ notification: Notification) { seal(false) }
    func windowWillClose(_ notification: Notification) { seal(false) }
    func applicationWillTerminate(_ notification: Notification) { seal(false) }
  }
#endif
