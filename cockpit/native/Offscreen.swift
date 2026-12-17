#if OFFSCREEN
  import AppKit
  import WebKit

  // Test target only. No window, activation, input, page scripting or desktop capture.
  @main @MainActor
  struct Offscreen {
    static func main() {
      guard #available(macOS 27.0, *), CommandLine.arguments.count == 2,
        let panel = Panel(CommandLine.arguments[1]),
        NSApplication.shared.setActivationPolicy(.prohibited)
      else { exit(2) }
      let browser = PanelBrowser(panel)
      let frame = CGRect(x: 0, y: 0, width: 1440, height: 900)
      browser.invalidated = { exit(4) }
      browser.open(frame: frame) { view in
        browser.finished = {
          DispatchQueue.main.asyncAfter(deadline: .now() + 3) {
            guard view.window == nil, view.bounds.size == frame.size else { exit(5) }
            let options = WKSnapshotConfiguration()
            options.afterScreenUpdates = false
            view.takeSnapshot(with: options) { image, error in
              guard error == nil, let data = image?.tiffRepresentation,
                let bitmap = NSBitmapImageRep(data: data),
                let png = bitmap.representation(using: .png, properties: [:])
              else { exit(6) }
              do {
                let file = URL(fileURLWithPath: "out/panel-\(UUID().uuidString).png")
                try png.write(to: file, options: .withoutOverwriting)
                print(file.lastPathComponent)
                exit(0)
              } catch { exit(7) }
            }
          }
        }
      }
      DispatchQueue.main.asyncAfter(deadline: .now() + 15) { exit(8) }
      withExtendedLifetime(browser) { RunLoop.main.run() }
      exit(9)
    }
  }
#endif
