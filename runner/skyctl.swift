// runner/autoloop.py runs this helper to read and drive Skydive's own menus, and nothing else.
// It needs Accessibility, so it only works from a process Orca started on the second Mac.
//   skyctl status        one JSON line: running, menu items enabled, the texts Skydive shows
//   skyctl open          start Skydive, or bring it forward
//   skyctl menu TITLE    choose one of Skydive's menu items, such as "Start Voice" or "Stop Skydive"
//   skyctl press LABEL   press a button in Skydive's own windows, such as "Continue"
import AppKit
import ApplicationServices

let bundle = "com.openai.sky.dive"

func skydive() -> NSRunningApplication? {
  NSRunningApplication.runningApplications(withBundleIdentifier: bundle).first
}

func value(_ element: AXUIElement, _ name: String) -> AnyObject? {
  var result: AnyObject?
  AXUIElementCopyAttributeValue(element, name as CFString, &result)
  return result
}

func text(_ element: AXUIElement, _ name: String) -> String {
  value(element, name) as? String ?? ""
}

func walk(_ element: AXUIElement, depth: Int = 0, _ visit: (AXUIElement) -> Void) {
  guard depth < 25 else { return }
  visit(element)
  for child in value(element, kAXChildrenAttribute) as? [AXUIElement] ?? [] {
    walk(child, depth: depth + 1, visit)
  }
}

func menuItems(_ app: AXUIElement) -> [AXUIElement] {
  guard let bar = value(app, kAXMenuBarAttribute) else { return [] }
  var items: [AXUIElement] = []
  // The first menu is Apple's, which lists other apps; only Skydive's own menus are read.
  let menus = value(bar as! AXUIElement, kAXChildrenAttribute) as? [AXUIElement] ?? []
  for menu in menus.dropFirst() {
    walk(menu) {
      if text($0, kAXRoleAttribute) == "AXMenuItem" { items.append($0) }
    }
  }
  return items
}

func emit(_ object: [String: Any]) {
  let data = try! JSONSerialization.data(withJSONObject: object, options: [.sortedKeys])
  print(String(decoding: data, as: UTF8.self))
}

let args = Array(CommandLine.arguments.dropFirst())
guard AXIsProcessTrusted() else {
  emit(["error": "no accessibility: run from a terminal Orca opened"])
  exit(3)
}
switch args.first ?? "" {
case "status":
  guard let app = skydive() else {
    emit(["running": false])
    exit(0)
  }
  let root = AXUIElementCreateApplication(app.processIdentifier)
  var enabled: [String] = []
  for item in menuItems(root) where value(item, kAXEnabledAttribute) as? Bool == true {
    enabled.append(text(item, kAXTitleAttribute))
  }
  var shown: [String] = []
  for window in value(root, kAXWindowsAttribute) as? [AXUIElement] ?? [] {
    walk(window) {
      for name in [kAXValueAttribute, kAXDescriptionAttribute] {
        let words = text($0, name)
        if !words.isEmpty && text($0, kAXRoleAttribute) != "AXTextArea" { shown.append(words) }
      }
    }
  }
  emit(["running": true, "active": app.isActive, "menu": enabled, "shown": shown])
case "open":
  guard let url = NSWorkspace.shared.urlForApplication(withBundleIdentifier: bundle) else {
    emit(["error": "Skydive is not installed"])
    exit(4)
  }
  let done = DispatchSemaphore(value: 0)
  NSWorkspace.shared.openApplication(at: url, configuration: NSWorkspace.OpenConfiguration()) {
    _, error in
    emit(["open": error.map { "\($0)" } ?? "ok"])
    done.signal()
  }
  done.wait()
case "menu" where args.count == 2:
  guard let app = skydive() else {
    emit(["error": "Skydive is not running"])
    exit(4)
  }
  let item = menuItems(AXUIElementCreateApplication(app.processIdentifier)).first {
    text($0, kAXTitleAttribute) == args[1] && value($0, kAXEnabledAttribute) as? Bool == true
  }
  guard let item else {
    emit(["menu": args[1], "pressed": false])
    exit(5)
  }
  let pressed = AXUIElementPerformAction(item, kAXPressAction as CFString) == .success
  emit(["menu": args[1], "pressed": pressed])
case "press" where args.count == 2:
  guard let app = skydive() else {
    emit(["error": "Skydive is not running"])
    exit(4)
  }
  var button: AXUIElement?
  let root = AXUIElementCreateApplication(app.processIdentifier)
  for window in value(root, kAXWindowsAttribute) as? [AXUIElement] ?? [] {
    walk(window) {
      let label = [text($0, kAXDescriptionAttribute), text($0, kAXTitleAttribute)]
      if button == nil && label.contains(args[1]) && text($0, kAXRoleAttribute) == "AXButton" {
        button = $0
      }
    }
  }
  guard let button else {
    emit(["press": args[1], "pressed": false])
    exit(5)
  }
  let pressed = AXUIElementPerformAction(button, kAXPressAction as CFString) == .success
  emit(["press": args[1], "pressed": pressed])
default:
  print("usage: skyctl status | open | menu TITLE | press LABEL")
  exit(2)
}
