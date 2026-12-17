// Independent, empty background. Only the associated pipe can request normal closure.
private struct BackdropState {
  private(set) var announced = false
  private(set) var confirmed = false
  private var failed = false

  mutating func announce(key: Bool, visible: Bool) -> Bool {
    guard key, visible, !failed, !announced else { return false }
    announced = true
    return true
  }

  mutating func stop(_ bytes: [UInt8]) -> Bool {
    guard announced, !failed, !confirmed, bytes == Array("stopped\n".utf8) else {
      failed = true
      return false
    }
    confirmed = true
    return true
  }
}

#if BACKDROP_CHECKS
  @main
  struct BackdropChecks {
    static func main() {
      var initial = BackdropState()
      let stop = Array("stopped\n".utf8)
      precondition(!initial.announce(key: false, visible: true))
      precondition(!initial.announce(key: true, visible: false))
      var early = initial
      precondition(!early.stop(stop) && !early.announce(key: true, visible: true))
      precondition(initial.announce(key: true, visible: true))
      precondition(!initial.announce(key: true, visible: true))
      for line in ["", "enable\n", "finish\n", "stopped", "stopped\r\n", "x\n"] {
        var invalid = initial
        precondition(!invalid.stop(Array(line.utf8)) && !invalid.stop(stop) && !invalid.confirmed)
      }
      precondition(initial.stop(stop) && initial.confirmed)
      print("Backdrop protocol checks passed")
    }
  }
#else
  import AppKit

  @main @MainActor
  private final class Backdrop: NSObject, NSApplicationDelegate, NSWindowDelegate {
    private var state = BackdropState()
    private let window = NSWindow(
      contentRect: .zero, styleMask: [.titled, .closable],
      backing: .buffered, defer: true)

    static func main() {
      guard CommandLine.arguments.count == 1 else { exit(2) }
      for fd in [STDIN_FILENO, STDOUT_FILENO] {
        var info = stat()
        guard fstat(fd, &info) == 0, info.st_mode & S_IFMT == S_IFIFO else { exit(2) }
      }
      // Loss of the reader must not dismiss the background.
      guard fcntl(STDOUT_FILENO, F_SETNOSIGPIPE, 1) == 0 else { exit(2) }
      let app = NSApplication.shared
      let backdrop = Backdrop()
      app.delegate = backdrop
      app.setActivationPolicy(.regular)
      withExtendedLifetime(backdrop) { app.run() }
    }

    func applicationDidFinishLaunching(_ notification: Notification) {
      guard let screen = window.screen ?? NSScreen.main else { exit(2) }
      window.isReleasedWhenClosed = false
      window.delegate = self
      window.title = "NERO · 背景"
      window.isMovable = false
      window.isOpaque = true
      window.backgroundColor = .black
      window.setFrame(screen.visibleFrame, display: true)
      window.makeKeyAndOrderFront(nil)
      checkReady()
    }

    func windowDidBecomeKey(_ notification: Notification) { checkReady() }
    func windowDidChangeOcclusionState(_ notification: Notification) { checkReady() }

    private func checkReady() {
      guard
        state.announce(
          key: window.isKeyWindow,
          visible: window.isVisible && window.occlusionState.contains(.visible))
      else { return }
      window.display()
      do { try FileHandle.standardOutput.write(contentsOf: Data("ready\n".utf8)) } catch { return }
      DispatchQueue.global(qos: .utility).async { [self] in
        var bytes = [UInt8]()
        var byte: UInt8 = 0
        while bytes.count < 8 && read(STDIN_FILENO, &byte, 1) == 1 {
          bytes.append(byte)
          if byte == 10 { break }
        }
        let message = bytes
        DispatchQueue.main.async {
          if self.state.stop(message) { self.window.close() }
        }
      }
    }

    func windowWillClose(_ notification: Notification) { exit(state.confirmed ? 0 : 13) }
    func applicationWillTerminate(_ notification: Notification) { exit(13) }
  }
#endif
