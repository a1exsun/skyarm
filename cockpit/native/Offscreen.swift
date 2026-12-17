#if OFFSCREEN
  import AppKit
  import WebKit

  // Test target only. No window, activation, input, page scripting or desktop capture.
  @main @MainActor
  struct Offscreen {
    static func main() {
      guard #available(macOS 27.0, *) else { exit(10) }
      let args = CommandLine.arguments
      let unrestrictedScheduling = args.count == 3 && args.last == "--observe-none"
      let review = unrestrictedScheduling || (args.count == 3 && args.last == "--observe")
      guard args.count == 2 || review, let panel = Panel(args[1])
      else { exit(2) }
      let app = NSApplication.shared
      let initial = app.activationPolicy()
      let setter = initial == .prohibited ? "skipped" : String(app.setActivationPolicy(.prohibited))
      let effective = app.activationPolicy()
      print("policy initial=\(initial.rawValue) setter=\(setter) effective=\(effective.rawValue)")
      guard effective == .prohibited else { exit(11) }
      let browser = PanelBrowser(panel)
      var expected: WKPreferences.InactiveSchedulingPolicy?
      browser.configureScheduling = { preferences in
        let original = preferences.inactiveSchedulingPolicy
        if unrestrictedScheduling { preferences.inactiveSchedulingPolicy = .none }
        let selected = preferences.inactiveSchedulingPolicy
        guard selected == (unrestrictedScheduling ? .none : original) else { exit(12) }
        expected = selected
        print("scheduling original=\(original.rawValue) selected=\(selected.rawValue)")
      }
      let frame = CGRect(x: 0, y: 0, width: 1440, height: 900)
      browser.invalidated = { exit(4) }
      browser.open(frame: frame) { view in
        guard app.activationPolicy() == .prohibited, view.window == nil else { exit(5) }
        let applied = view.configuration.preferences.inactiveSchedulingPolicy
        print("scheduling applied=\(applied.rawValue)")
        guard applied == expected else { exit(12) }
        browser.finished = {
          let start = DispatchTime.now()
          if review { print("loaded", start.uptimeNanoseconds) }
          let times = review ? [1000, 3300, 3670, 4100, 5500, 15500, 21000] : [3000]
          @MainActor func capture(_ index: Int) {
            DispatchQueue.main.asyncAfter(deadline: start + .milliseconds(times[index])) {
              guard app.activationPolicy() == .prohibited, view.window == nil,
                view.bounds.size == frame.size
              else { exit(5) }
              let options = WKSnapshotConfiguration()
              options.afterScreenUpdates = false
              if review { print("requested", index, DispatchTime.now().uptimeNanoseconds) }
              view.takeSnapshot(with: options) { image, error in
                guard error == nil, let data = image?.tiffRepresentation,
                  let bitmap = NSBitmapImageRep(data: data),
                  let png = bitmap.representation(using: .png, properties: [:])
                else { exit(6) }
                do {
                  let file = URL(fileURLWithPath: "out/panel-\(UUID().uuidString).png")
                  try png.write(to: file, options: .withoutOverwriting)
                  if review {
                    print(index, DispatchTime.now().uptimeNanoseconds, file.lastPathComponent)
                  } else {
                    print(file.lastPathComponent)
                  }
                  if index + 1 == times.count { exit(0) }
                  capture(index + 1)
                } catch { exit(7) }
              }
            }
          }
          capture(0)
        }
      }
      DispatchQueue.main.asyncAfter(deadline: .now() + (review ? 35 : 15)) { exit(8) }
      withExtendedLifetime(browser) { RunLoop.main.run() }
      exit(9)
    }
  }
#endif
