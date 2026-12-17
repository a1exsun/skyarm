import AppKit
import Security
import WebKit

private let requirementText = """
  identifier "com.openai.sky.dive" and anchor apple generic and certificate leaf[subject.OU] = "2DC432GLL2" and cdhash H"4b39055c2c4f6aba078b09c8c8e927ae06c2465d"
  """

private enum PanelFault: String, Error {
  case query = "panel_query"
  case owner = "panel_owner"
  case geometry = "panel_geometry"
}

private func owner(_ rows: [NSDictionary], screen: CGRect) throws(PanelFault) -> Int32? {
  var candidate: Int32?
  var first: CGRect?
  var count = 0
  for row in rows {
    guard let layer = row[kCGWindowLayer] as? Int else { throw .query }
    guard layer == 104 else { continue }
    guard let pid = row[kCGWindowOwnerPID] as? Int32, pid > 1,
      candidate == nil || candidate == pid
    else { throw .owner }
    count += 1
    guard count <= 2, let alpha = row[kCGWindowAlpha] as? Double, alpha > 0, alpha <= 1,
      let bounds = row[kCGWindowBounds] as? NSDictionary,
      let rect = CGRect(dictionaryRepresentation: bounds as CFDictionary),
      rect.size.width >= 180, rect.size.height >= 24,
      rect.width <= screen.width * 0.60, rect.height <= screen.height * 0.45,
      screen.contains(rect), abs(rect.midX - screen.midX) <= screen.width * 0.12,
      rect.minY <= screen.minY + screen.height * 0.10,
      first?.intersects(rect) != false
    else { throw .geometry }
    candidate = pid
    first = rect
  }
  return candidate
}

private struct Transfer {
  enum Front { case launcher, own, unknown, other }
  var verified = false
  var returned = false
  let start: Int64
  private var gap: Int64?
  private var current = Front.unknown
  init(_ time: Int64) {
    start = time
    gap = time
  }

  mutating func sample(_ front: Front, focused: Bool, time: Int64) -> String? {
    current = front
    if returned { return "repeat_loss" }
    guard time >= start, time - start < 30_000_000_000 else { return "launcher_timeout" }
    if front == .unknown || front == .other { return "unverified" }
    if let gap, time - gap >= 250_000_000 { return "panel_missing" }
    if front == .launcher {
      verified = true
      gap = nil
    } else if front == .own && focused && verified {
      returned = true
    } else if gap == nil {
      gap = time
    }
    return nil
  }

  func activationOnly(down: Bool, first: Bool, visible: Bool) -> Bool {
    verified && (current == .launcher || returned) && down && first && visible
  }
}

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
      let screen = CGRect(x: 0, y: 0, width: 1728, height: 1117)
      func row(_ pid: Int32, _ rect: CGRect, _ layer: Int = 104, _ alpha: Double = 1)
        -> NSDictionary
      {
        [
          kCGWindowLayer: layer, kCGWindowOwnerPID: pid, kCGWindowAlpha: alpha,
          kCGWindowBounds: rect.dictionaryRepresentation,
        ] as NSDictionary
      }
      let small = CGRect(x: 610, y: 6, width: 509, height: 150)
      let large = CGRect(x: 575, y: 0, width: 579, height: 243)
      let one = row(22, small)
      let two = row(22, large)
      precondition((try? owner([one, two], screen: screen)) == 22)
      precondition((try? owner([one, row(33, large, 103)], screen: screen)) == 22)
      for rows in [
        [], [row(22, small, 103)], [one, row(33, large)], [one, two, one],
        [row(0, small)], [row(22, screen)], [row(22, small, 104, 0)],
        [row(22, small.offsetBy(dx: 400, dy: 0))], [row(22, small.offsetBy(dx: 0, dy: 300))],
        [NSDictionary()],
      ] {
        precondition((try? owner(rows, screen: screen)) == nil)
      }
      var requirement: SecRequirement?
      precondition(
        SecRequirementCreateWithString(requirementText as CFString, [], &requirement)
          == errSecSuccess)
      var pending = Transfer(0)
      precondition(pending.sample(.unknown, focused: false, time: 1) == "unverified")
      precondition(!pending.activationOnly(down: true, first: true, visible: true))
      precondition(pending.sample(.other, focused: false, time: 2) == "unverified")
      var missing = Transfer(0)
      precondition(missing.sample(.own, focused: false, time: 1) == nil)
      precondition(missing.sample(.own, focused: true, time: 2) == nil && !missing.returned)
      precondition(!missing.activationOnly(down: true, first: true, visible: true))
      precondition(missing.sample(.own, focused: true, time: 250_000_000) == "panel_missing")
      precondition(
        pending.sample(.launcher, focused: false, time: 250_000_000) == "panel_missing")
      var valid = Transfer(0)
      precondition(valid.sample(.launcher, focused: false, time: 1) == nil)
      precondition(valid.activationOnly(down: true, first: true, visible: true))
      precondition(!valid.activationOnly(down: false, first: true, visible: true))
      precondition(!valid.activationOnly(down: true, first: false, visible: true))
      precondition(!valid.activationOnly(down: true, first: true, visible: false))
      var timeout = valid
      var unknown = valid
      precondition(unknown.sample(.unknown, focused: false, time: 2) == "unverified")
      precondition(!unknown.activationOnly(down: true, first: true, visible: true))
      precondition(
        timeout.sample(.launcher, focused: false, time: 30_000_000_000) == "launcher_timeout")
      precondition(valid.sample(.own, focused: false, time: 3) == nil && !valid.returned)
      precondition(!valid.activationOnly(down: true, first: true, visible: true))
      precondition(valid.sample(.own, focused: true, time: 4) == nil && valid.returned)
      precondition(valid.activationOnly(down: true, first: true, visible: true))
      precondition(valid.sample(.launcher, focused: false, time: 5) == "repeat_loss")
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

  private func note(_ code: String) {
    do {
      try FileHandle.standardError.write(contentsOf: Data("\(now()) \(code)\n".utf8))
    } catch { exit(13) }
  }

  @MainActor
  private func official(_ app: NSRunningApplication) -> Bool {
    let bundle = FileManager.default.homeDirectoryForCurrentUser.appendingPathComponent(
      ".codex/skydive/Skydive.app")
    let path = bundle.appendingPathComponent("Contents/MacOS/Skydive")
    guard app.bundleIdentifier == "com.openai.sky.dive", !app.isTerminated,
      app.processIdentifier > 1,
      app.bundleURL?.path == bundle.path, app.executableURL?.path == path.path,
      path.resolvingSymlinksInPath().path == path.path
    else { return false }
    var requirement: SecRequirement?
    var guest: SecCode?
    let attrs = [kSecGuestAttributePid as String: NSNumber(value: app.processIdentifier)]
    guard
      SecRequirementCreateWithString(requirementText as CFString, [], &requirement)
        == errSecSuccess,
      let requirement,
      SecCodeCopyGuestWithAttributes(nil, attrs as CFDictionary, [], &guest) == errSecSuccess,
      let guest,
      SecCodeCheckValidity(guest, .noNetworkAccess, requirement)
        == errSecSuccess
    else { return false }
    return !app.isTerminated
      && NSWorkspace.shared.frontmostApplication == NSRunningApplication.current
  }

  private final class Shield: NSView {
    override var acceptsFirstResponder: Bool { true }
  }

  private final class Station: NSWindow {
    var audit: Audit?
    var ready = false
    var onFailure: ((String) -> Void)?
    var admit: ((Bool) -> Bool)?
    var activationDown = false
    let shield = Shield()

    func endCapture() {
      audit?.stop()
      onFailure?("edge")
    }
    override func sendEvent(_ event: NSEvent) {
      guard event.type == .leftMouseDown || event.type == .leftMouseUp, event.window === self,
        let view = contentView as? WKWebView
      else { return super.sendEvent(event) }
      let received = now()
      let p = view.convert(event.locationInWindow, from: nil)
      let b = view.bounds
      guard view.visibleRect.contains(p),
        let point = Audit.point(
          p.x - b.minX, view.isFlipped ? p.y - b.minY : b.maxY - p.y, b.width, b.height)
      else {
        if audit?.edges.last?.down == true {
          endCapture()
          return
        }
        return super.sendEvent(event)
      }
      let down = event.type == .leftMouseDown
      guard ready, audit?.stopped == false, let admit else {
        onFailure?("input")
        return
      }
      let activationOnly = admit(down)
      if activationOnly {
        guard shield.superview === view,
          view.hitTest(view.convert(p, to: view.superview)) === shield
        else {
          onFailure?("input")
          return
        }
        activationDown = true
        note("activation_down")
      }
      audit?.receive(
        down: down, ns: received, point: point,
        width: b.width, height: b.height)
      guard audit?.stopped == false else {
        onFailure?("edge")
        return
      }
      if !down && activationDown {
        activationDown = false
        shield.removeFromSuperview()
        note("activation_up")
        return
      }
      super.sendEvent(event)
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
    private var transfer: Transfer?
    private var launcher: NSRunningApplication?
    private var activationLimit: Int64?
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
      else {
        note("fail_startup")
        exit(13)
      }

      let app = NSApplication.shared
      guard app.activationPolicy() == .prohibited, !app.isActive else {
        note("fail_startup")
        exit(13)
      }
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
        DispatchQueue.main.async { self.seal(false, "pipe") }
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
        if station?.ready != true { seal(false, "ready_timeout") }
      }
    }

    private func control(_ line: String) {
      let instant = now()
      if let station {
        seal(
          Supervision.accept(line, audit: &station.audit, ready: station.ready, now: instant)
            == .finish && transfer?.returned != false, "control")
      }
      guard #available(macOS 14, *),
        let audit = preparation.register(
          line, prohibited: NSApp.activationPolicy() == .prohibited,
          active: NSApp.isActive, hasStation: station != nil, now: instant)
      else { seal(false, "registration") }
      let expires = audit.registration.expiresNS
      deadline = min(preparation.deadline, expires)
      NSApp.setActivationPolicy(.regular)
      guard NSApp.activationPolicy() == .regular, now() < deadline else { seal(false) }
      let station = Station(
        contentRect: NSRect(x: 0, y: 0, width: 1200, height: 800),
        styleMask: [.titled, .closable, .resizable], backing: .buffered, defer: true)
      self.station = station
      station.audit = audit
      station.onFailure = { [self] in seal(false, $0) }
      station.admit = { [self] down in admit(down) }
      DispatchQueue.main.asyncAfter(deadline: .now() + .nanoseconds(Int(max(0, expires - now())))) {
        [self] in seal(false, "expired")
      }
      station.isReleasedWhenClosed = false
      station.delegate = self
      station.title = "NERO · 等待前台 · unverified"
      station.center()
      station.makeKeyAndOrderFront(nil)
      if !NSApp.isActive { NSApp.activate() }
      checkFocus()

    }

    private func seal(_ success: Bool, _ reason: String = "startup") -> Never {
      if !success { note("fail_" + reason) }
      guard let station else { exit(13) }
      station.ready = false
      station.ignoresMouseEvents = true
      if !success { station.audit?.stop() }
      guard let audit = station.audit, var data = try? JSONEncoder().encode(audit) else {
        if success { note("fail_output") }
        exit(13)
      }
      data.append(10)
      do {
        try FileHandle.standardOutput.write(contentsOf: data)
        try FileHandle.standardOutput.synchronize()
      } catch {
        if success { note("fail_output") }
        exit(13)
      }
      if success { note("finish") }
      exit(success ? 0 : 13)
    }

    private var visible: Bool {
      guard let station else { return false }
      return station.isVisible && station.occlusionState.contains(.visible)
    }

    private func lost(_ code: String) {
      note(code)
      guard code == "lost_key", NSApp.isActive else { seal(false, "panel_inactive") }
      guard let station, station.ready, station.audit?.edges.isEmpty == true else {
        seal(false, "focus")
      }
      guard visible else { seal(false, "occluded") }
      if transfer?.returned == true { seal(false, "repeat_loss") }
      if transfer == nil {
        transfer = Transfer(now())
        guard let view = station.contentView else { seal(false, "focus") }
        station.shield.frame = view.bounds
        station.shield.autoresizingMask = [.width, .height]
        view.addSubview(station.shield, positioned: .above, relativeTo: nil)
        guard station.makeFirstResponder(station.shield) else { seal(false, "input") }
        poll()
      } else {
        inspect()
      }
    }

    private func poll() {
      guard transfer?.returned == false else { return }
      inspect()
      if transfer?.returned == false {
        DispatchQueue.main.asyncAfter(deadline: .now() + .milliseconds(50)) { [self] in poll() }
      }
    }

    private func inspect(keepShield: Bool = false) {
      guard let station, var state = transfer, !state.returned else { return }
      guard visible else { seal(false, "occluded") }
      guard NSApp.isActive, NSWorkspace.shared.frontmostApplication == NSRunningApplication.current
      else { seal(false, "panel_inactive") }
      var front = Transfer.Front.own
      if !station.isKeyWindow && station.audit?.edges.isEmpty == true {
        guard let number = CGWindowID(exactly: station.windowNumber), number != 0,
          let rows = CGWindowListCopyWindowInfo(.optionOnScreenAboveWindow, number)
            as? [NSDictionary]
        else { seal(false, "panel_query") }
        do {
          if let pid = try owner(rows, screen: CGDisplayBounds(CGMainDisplayID())) {
            guard let app = NSRunningApplication(processIdentifier: pid),
              app.processIdentifier == pid
            else { seal(false, "panel_owner") }
            guard launcher == nil || launcher == app else { seal(false, "panel_changed") }
            guard official(app) else { seal(false, "panel_signature") }
            guard NSApp.isActive, visible, !station.isKeyWindow else {
              seal(false, "panel_inactive")
            }
            launcher = app
            front = .launcher
          }
        } catch { seal(false, error.rawValue) }
      }
      let instant = now()
      if let limit = activationLimit, instant >= limit { seal(false, "transition_timeout") }
      if let failure = state.sample(
        front, focused: NSApp.isActive && station.isKeyWindow, time: instant)
      {
        seal(false, failure)
      }
      if state.verified && transfer?.verified == false {
        note("panel_verified")
        note("verified")
      }
      transfer = state
      if state.returned {
        launcher = nil
        if !station.activationDown && !keepShield { station.shield.removeFromSuperview() }
        note("returned")
      }
    }

    private func admit(_ down: Bool) -> Bool {
      guard let station, visible else { seal(false, "occluded") }
      let entering = down && transfer?.returned == false
      inspect(keepShield: entering)
      if !entering {
        guard NSApp.isActive, station.isKeyWindow, transfer?.returned != false,
          NSWorkspace.shared.frontmostApplication == NSRunningApplication.current
        else { seal(false, "input") }
        return false
      }
      guard
        transfer?.activationOnly(
          down: down, first: station.audit?.edges.isEmpty == true, visible: visible) == true
      else { seal(false, "input") }
      activationLimit = now() + 250_000_000
      return true
    }

    private func checkFocus() {
      inspect()
      guard let station, !station.ready else { return }
      switch focus.check(
        active: NSApp.isActive, key: station.isKeyWindow, visible: visible,
        expired: now() >= deadline)
      {
      case .wait: return
      case .load: open()
      case .abort: seal(false, "focus")
      }
    }

    func applicationDidBecomeActive(_ notification: Notification) {
      guard preparation.admitted else { seal(false) }
      checkFocus()
    }
    func windowDidBecomeKey(_ notification: Notification) { checkFocus() }
    func windowDidChangeOcclusionState(_ notification: Notification) {
      if focus.admitted && !visible { seal(false, "occluded") }
      checkFocus()
    }
    func applicationDidResignActive(_ notification: Notification) { lost("lost_active") }

    private func verifyFocus() {
      guard let station, focus.admitted, NSApp.isActive, station.isKeyWindow, visible,
        now() < deadline
      else { seal(false, "focus") }
    }

    private func open() {
      guard let station else { seal(false) }
      browser.failed = { [self] in seal(false, "navigation") }
      browser.finished = { [self] in
        verifyFocus()
        station.ready = true
        note("ready")
      }
      browser.invalidated = { [self] in seal(false, "navigation") }
      browser.open(frame: .zero) { [self] view in
        station.title = "NERO · 合成复看 · unverified"
        station.contentView = view
        verifyFocus()
      }
    }

    func windowDidResignKey(_ notification: Notification) { lost("lost_key") }
    func windowWillClose(_ notification: Notification) { seal(false, "closed") }
    func applicationWillTerminate(_ notification: Notification) { seal(false, "terminated") }
  }
#endif
