import AppKit
import WebKit

#if HOST_V3
  struct HostFocus {
    enum Decision { case wait, load, abort }
    private(set) var admitted = false
    mutating func check(active: Bool, key: Bool, visible: Bool, expired: Bool) -> Decision {
      if expired || (admitted && (!active || !key)) { return .abort }
      guard !admitted, active, key, visible else { return .wait }
      admitted = true
      return .load
    }
  }
#endif

#if !OFFSCREEN
  private func now() -> Int64 {
    Int64(clock_gettime_nsec_np(CLOCK_UPTIME_RAW))
  }

  private final class Station: NSWindow {
    var audit: Audit?
    var ready = false
    var onFailure: (() -> Void)?
    private var sealed = false

    func endCapture() {
      sealed = true
      audit?.stop()
      onFailure?()
    }

    func control(_ line: String) {
      guard !sealed else { return }
      if audit != nil {
        audit?.advance(line)
      } else if !ready, let reg = Registration.pinned(line, now: now()) {
        audit = Audit(reg)
      } else {
        endCapture()
      }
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
    #if HOST_V3
      private var focus = HostFocus()
      private var deadline: Int64 = 0
    #endif
    private let browser: PanelBrowser
    private let supervised: Bool
    private let station = Station(
      contentRect: NSRect(x: 0, y: 0, width: 1200, height: 800),
      styleMask: [.titled, .closable, .resizable], backing: .buffered, defer: true)
    init(_ panel: Panel, supervised: Bool) {
      browser = PanelBrowser(panel)
      self.supervised = supervised
    }

    static func main() {
      guard #available(macOS 27.0, *) else { exit(2) }
      let args = CommandLine.arguments
      let supervised = args.count == 4 && args[2] == "--audit" && args[3] == "--supervised"
      guard args.count == 2 || (args.count == 3 && args[2] == "--audit") || supervised,
        let panel = Panel(args[1])
      else { exit(2) }
      #if HOST_V3
        guard supervised else { exit(2) }
      #endif
      if supervised {
        var input = stat()
        var output = stat()
        guard fstat(STDIN_FILENO, &input) == 0, input.st_mode & S_IFMT == S_IFIFO,
          fstat(STDOUT_FILENO, &output) == 0, output.st_mode & S_IFMT == S_IFREG,
          output.st_size == 0, output.st_nlink == 1, output.st_mode & 0o777 == 0o600
        else { exit(13) }
      }
      let app = NSApplication.shared
      let host = Host(panel, supervised: supervised)
      app.delegate = host
      app.setActivationPolicy(.regular)
      if args.count == 3 { host.listen() }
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
        DispatchQueue.main.async { self.station.endCapture() }
      }
    }

    func applicationDidFinishLaunching(_ notification: Notification) {
      if supervised {
        station.onFailure = { [self] in seal(false) }
        #if HOST_V3
          guard NSApp.activationPolicy() == .regular else { seal(false) }
          deadline = now() + 30_000_000_000
          do {
            try FileHandle.standardError.write(contentsOf: Data("prepared\n".utf8))
          } catch { seal(false) }
        #endif
        listen()
        DispatchQueue.main.asyncAfter(deadline: .now() + 30) { [self] in
          if !station.ready { seal(false) }
        }
      } else {
        open()
      }
    }

    private func control(_ line: String) {
      guard supervised else { return station.control(line) }
      let instant = now()
      switch Supervision.accept(line, audit: &station.audit, ready: station.ready, now: instant) {
      case .open:
        guard let expires = station.audit?.registration.expiresNS else { seal(false) }
        DispatchQueue.main.asyncAfter(deadline: .now() + .nanoseconds(Int(expires - instant))) {
          [self] in seal(false)
        }
        #if HOST_V3
          guard #available(macOS 14, *), instant < deadline else { seal(false) }
          deadline = min(deadline, expires)
          station.isReleasedWhenClosed = false
          station.delegate = self
          station.title = "NERO · 等待前台 · unverified"
          station.center()
          station.makeKeyAndOrderFront(nil)
          if !NSApp.isActive { NSApp.activate() }
          checkFocus()
        #else
          open()
        #endif
      case .finish: seal(true)
      case .abort: seal(false)
      }
    }

    private func seal(_ success: Bool) -> Never {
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

    #if HOST_V3
      private var visible: Bool { station.isVisible && station.occlusionState.contains(.visible) }

      private func checkFocus() {
        guard station.audit != nil, !station.ready else { return }
        switch focus.check(
          active: NSApp.isActive, key: station.isKeyWindow, visible: visible,
          expired: now() >= deadline)
        {
        case .wait: return
        case .load: open()
        case .abort: seal(false)
        }
      }
      func applicationDidBecomeActive(_ notification: Notification) { checkFocus() }
      func windowDidBecomeKey(_ notification: Notification) { checkFocus() }
      func windowDidChangeOcclusionState(_ notification: Notification) { checkFocus() }
      func applicationDidResignActive(_ notification: Notification) {
        if station.audit != nil { seal(false) }
      }

      private func verifyFocus() {
        guard focus.admitted, NSApp.isActive, station.isKeyWindow, visible, now() < deadline
        else { seal(false) }
      }
    #endif

    private func open() {
      if supervised { browser.failed = { [self] in seal(false) } }
      browser.finished = { [station] in
        #if HOST_V3
          self.verifyFocus()
        #endif
        station.ready = true
      }
      browser.invalidated = { [station] in station.endCapture() }
      browser.open(frame: .zero) { [station] view in
        station.isReleasedWhenClosed = false
        station.delegate = self
        station.title = "NERO · 合成复看 · unverified"
        station.contentView = view
        #if HOST_V3
          self.verifyFocus()
        #else
          station.center()
          station.makeKeyAndOrderFront(nil)
        #endif
      }
    }

    func windowDidResignKey(_ notification: Notification) { station.endCapture() }
    func windowWillClose(_ notification: Notification) {
      if supervised { seal(false) }
      NSApp.terminate(nil)
    }
    func applicationWillTerminate(_ notification: Notification) {
      if supervised { seal(false) }
      if let audit = station.audit, let data = try? JSONEncoder().encode(audit) {
        print(String(decoding: data, as: UTF8.self))
      }
    }

  }
#endif

@MainActor
final class PanelBrowser: NSObject, WKUIDelegate, WKNavigationDelegate {
  private let panel: Panel
  private var initial = true
  var finished: () -> Void = {}
  var invalidated: () -> Void = {}
  var failed: () -> Void = {}
  #if OFFSCREEN
    var configureScheduling: (WKPreferences) -> Void = { _ in }
  #endif

  init(_ panel: Panel) { self.panel = panel }

  func open(frame: CGRect, attach: @escaping (WKWebView) -> Void) {
    WKContentRuleListStore.default().compileContentRuleList(
      forIdentifier: "SkyarmPanel", encodedContentRuleList: panel.rules
    ) { [self] rules, error in
      guard let rules, error == nil else {
        failed()
        exit(3)
      }
      let config = WKWebViewConfiguration()
      config.websiteDataStore = .nonPersistent()
      config.preferences.javaScriptCanOpenWindowsAutomatically = false
      config.allowsAirPlayForMediaPlayback = false
      config.userContentController.add(rules)
      #if OFFSCREEN
        configureScheduling(config.preferences)
      #endif
      let view = WKWebView(frame: frame, configuration: config)
      view.uiDelegate = self
      view.navigationDelegate = self
      view.allowsLinkPreview = false
      attach(view)
      view.load(URLRequest(url: URL(string: panel.root)!))
    }
  }

  func webView(_ view: WKWebView, decidePolicyFor action: WKNavigationAction) async
    -> WKNavigationActionPolicy
  {
    guard
      panel.permits(
        action.request, initial: initial, main: action.targetFrame?.isMainFrame == true,
        download: action.shouldPerformDownload)
    else {
      failed()
      return .cancel
    }
    initial = false
    return .allow
  }

  func webView(_ view: WKWebView, decidePolicyFor response: WKNavigationResponse) async
    -> WKNavigationResponsePolicy
  {
    guard response.isForMainFrame, response.canShowMIMEType,
      let http = response.response as? HTTPURLResponse, panel.accepts(http)
    else {
      failed()
      return .cancel
    }
    return .allow
  }

  func webView(
    _ view: WKWebView, didReceiveServerRedirectForProvisionalNavigation navigation: WKNavigation!
  ) {
    view.stopLoading()
    invalidated()
  }
  func webView(_ view: WKWebView, didFinish navigation: WKNavigation!) {
    if view.url?.absoluteString == panel.root { finished() } else { invalidated() }
  }
  func webViewWebContentProcessDidTerminate(_ view: WKWebView) { invalidated() }
  func webView(_ view: WKWebView, didFail navigation: WKNavigation!, withError error: Error) {
    failed()
  }
  func webView(
    _ view: WKWebView, didFailProvisionalNavigation navigation: WKNavigation!,
    withError error: Error
  ) {
    failed()
  }
  func webView(_ view: WKWebView, didReceive challenge: URLAuthenticationChallenge) async -> (
    URLSession.AuthChallengeDisposition, URLCredential?
  ) {
    (.cancelAuthenticationChallenge, nil)
  }
  func webView(
    _ view: WKWebView, createWebViewWith configuration: WKWebViewConfiguration,
    for action: WKNavigationAction, windowFeatures: WKWindowFeatures
  ) -> WKWebView? { nil }
  func webView(
    _ view: WKWebView, runOpenPanelWith parameters: WKOpenPanelParameters,
    initiatedByFrame frame: WKFrameInfo
  ) async -> [URL]? { nil }
  func webView(
    _ view: WKWebView, decideMediaCapturePermissionsFor origin: WKSecurityOrigin,
    initiatedBy frame: WKFrameInfo, type: WKMediaCaptureType
  ) async -> WKPermissionDecision { .deny }
  @available(macOS 27.0, *)
  func webView(
    _ view: WKWebView, requestGeolocationPermissionFor origin: WKSecurityOrigin,
    initiatedBy frame: WKFrameInfo
  ) async -> WKPermissionDecision { .deny }
}
