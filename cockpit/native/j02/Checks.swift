import Foundation

@main
struct Checks {
  static func main() throws {
    for bad in ["0", "80", "65536", "08080", "8000/", "8000@host", "8000?x"] {
      precondition(Panel(bad) == nil)
    }
    let panel = Panel("53001")!
    let root = URLRequest(url: URL(string: panel.root)!)
    var post = root
    post.httpMethod = "POST"
    precondition(!panel.permits(post, initial: true, main: true, download: false))
    precondition(panel.permits(root, initial: true, main: true, download: false))
    precondition(!panel.permits(root, initial: true, main: false, download: false))
    precondition(!panel.permits(root, initial: false, main: true, download: false))
    precondition(!panel.permits(root, initial: true, main: true, download: true))
    for url in ["https://example.invalid/", panel.root + "review", "http://127.0.0.1:53002/"] {
      let request = URLRequest(url: URL(string: url)!)
      precondition(!panel.permits(request, initial: true, main: true, download: false))
    }
    let rules =
      try JSONSerialization.jsonObject(with: Data(panel.rules.utf8)) as! [[String: [String: Any]]]
    precondition(rules.first?["action"]?["type"] as? String == "block")
    func allowed(_ url: String) -> Bool {
      var ok = false
      for rule in rules {
        let pattern = rule["trigger"]!["url-filter"] as! String
        if url.range(of: pattern, options: .regularExpression) != nil {
          ok = rule["action"]!["type"] as? String == "ignore-previous-rules"
        }
      }
      return ok
    }
    for path in ["", "j02.js", "j01.css", "review", "state", "1/rgb", "2/rgb", "123/rgb"] {
      precondition(allowed(panel.root + path))
    }
    for path in [
      "j01.js", "nero.js", "nero.css", "j02.css", "3/depth", "0/rgb", "01/rgb",
      "-1/rgb", "1/rgb?", "1/RGB", "1/rgb/extra", "review?x=1", "state/",
    ] {
      precondition(!allowed(panel.root + path))
    }
    for url in [
      "http://127.0.0.1:53002/", "http://127x0x0x1:53001/", "file:///tmp/",
      "https://example.invalid/", panel.root + "j02Xjs", panel.root + "state?",
      panel.root + "3/private",
    ] {
      precondition(!allowed(url))
    }
    func response(_ policy: String, _ status: Int = 200, _ extra: [String: String] = [:])
      -> HTTPURLResponse
    {
      let fields = [
        "Content-Type": "text/html", "Content-Security-Policy": policy,
        "Content-Length": "2715", "Cache-Control": "no-store",
        "Cross-Origin-Resource-Policy": "same-origin", "X-Content-Type-Options": "nosniff",
      ]
      return HTTPURLResponse(
        url: URL(string: panel.root)!, statusCode: status, httpVersion: nil,
        headerFields: fields.merging(extra) { _, new in new })!
    }
    precondition(panel.accepts(response(Panel.policy)))
    for field in [
      "Content-Length", "Cache-Control", "Cross-Origin-Resource-Policy", "X-Content-Type-Options",
      "Content-Type",
    ] {
      precondition(!panel.accepts(response(Panel.policy, 200, [field: "invalid"])))
    }
    let legacy = Panel.policy.replacingOccurrences(of: "img-src 'none'", with: "img-src blob:")
    precondition(!panel.accepts(response(legacy)))
    precondition(!panel.accepts(response("")) && !panel.accepts(response(Panel.policy, 302)))
    precondition(!panel.accepts(response(Panel.policy, 200, ["Content-Disposition": "attachment"])))

    // Same two-item fixture as evaluation/test_click_audit.py.
    let line = [
      "aaaaaaaaaaaaaaaa bbbbbbbbbbbbbbbb 1 500",
      "0d750ff7db4665208eb3ca2e35db4bcba32e0d55d261ab3a9bbf2f627b903a1f",
      "de55cdd9bcf038c0931f31dcdc03d51afed6974bf77a1e17eae62175f8fa4ba6",
      "5478d84ce576ae5287ba28c876364e8c0c34154bdfec33e94ca6b1cf372cebc0",
    ].joined(separator: " ")
    let reg = Registration.pinned(line, now: 2)!
    let single = [
      "aaaaaaaaaaaaaaaa bbbbbbbbbbbbbbbb 1 500",
      "d238e916928a0fd78e951fc38335fc359cd85eed65c78e9749432b140b874217",
      String(repeating: "c", count: 64),
    ].joined(separator: " ")
    var supervised: Audit?
    for bad in [nil, "finish", "takeover", "", line, single + " "] {
      precondition(Supervision.accept(bad, audit: &supervised, ready: false, now: 2) == .abort)
      precondition(supervised == nil)
    }
    precondition(Supervision.accept(single, audit: &supervised, ready: false, now: 2) == .open)
    for bad in [nil, "takeover", "next 2", "finish ", single] {
      var copy = supervised
      precondition(Supervision.accept(bad, audit: &copy, ready: true, now: 3) == .abort)
      precondition(copy?.stopped == true)
      precondition(Supervision.accept("finish", audit: &copy, ready: true, now: 4) == .abort)
    }
    for (ready, time) in [(false, Int64(3)), (true, 500)] {
      var copy = supervised
      precondition(Supervision.accept("finish", audit: &copy, ready: ready, now: time) == .abort)
      precondition(copy?.stopped == true)
    }
    var partial = supervised
    partial?.receive(down: true, ns: 3, point: [1, 2], width: 1200, height: 800)
    var complete = partial
    precondition(Supervision.accept("finish", audit: &partial, ready: true, now: 5) == .abort)
    precondition(partial?.stopped == true)
    complete?.receive(down: false, ns: 4, point: [1, 2], width: 1200, height: 800)
    for var sample in [supervised, complete] {
      precondition(Supervision.accept("finish", audit: &sample, ready: true, now: 5) == .finish)
      precondition(sample?.stopped == false && sample?.operator == "unverified")
    }
    precondition(Registration.pinned(line, now: 500) == nil)
    precondition(Registration.pinned(line, now: 1) == nil)
    precondition(Registration.pinned(String(line.dropLast()) + "1", now: 2) == nil)
    precondition(Audit.point(-1, 0, 5, 5) == nil && Audit.point(5, 0, 5, 5) == nil)
    let point = Audit.point(0, 799.99, 1200, 800)
    precondition(point == [0, 1023])
    var audit = Audit(reg)
    audit.receive(down: true, ns: 110, point: point, width: 1200, height: 800)
    var split = audit
    split.advance("next 2")
    precondition(split.stopped)
    for width: Double in [0, 1200.5, .nan, .infinity, 1300] {
      var invalid = audit
      invalid.receive(down: false, ns: 112, point: point, width: width, height: 800)
      precondition(invalid.stopped && invalid.clicks.isEmpty)
    }
    var orphan = Audit(reg)
    orphan.receive(down: false, ns: 111, point: point, width: 1200, height: 800)
    precondition(orphan.stopped && orphan.clicks.isEmpty)
    precondition(Audit.point(600, 400, 1200, 800) == [512, 512])
    precondition(Audit.point(1199.99, 0, 1200, 800) == [1023, 0])
    audit.receive(down: false, ns: 112, point: point, width: 1200, height: 800)
    audit.advance("next 2")
    audit.receive(down: true, ns: 210, point: point, width: 1200, height: 800)
    audit.receive(down: false, ns: 212, point: point, width: 1200, height: 800)
    precondition(!audit.stopped && audit.edges.map(\.order) == [1, 2, 3, 4])
    precondition(
      audit.clicks.map(\.seq) == [1, 2] && audit.clicks.map(\.commitment) == reg.commitments)
    let json = try JSONSerialization.jsonObject(with: JSONEncoder().encode(audit)) as! [String: Any]
    let rows = json["clicks"] as! [[String: Any]]
    let edges = json["edges"] as! [[String: Any]]
    for (i, edge) in edges.enumerated() {
      precondition(
        Set(edge.keys) == ["order", "click_seq", "ns", "target", "item", "down", "viewport"])
      precondition(edge["viewport"] as? [Int] == [1200, 800])
      precondition(edge["click_seq"] as? Int == i / 2 + 1)
      precondition(edge["down"] as? Bool == i.isMultiple(of: 2))
      if !i.isMultiple(of: 2) {
        precondition(edge["ns"] as? Int64 == audit.clicks[i / 2].ns)
        precondition(edge["target"] as? [Int] == audit.clicks[i / 2].target)
      }
    }
    precondition(Set(rows[1].keys) == ["seq", "ns", "window", "item", "commitment", "target"])
    precondition(json["operator"] as? String == "unverified")
    for time: Int64 in [212, 500] {
      var invalid = audit
      invalid.receive(down: true, ns: time, point: point, width: 1200, height: 800)
      precondition(invalid.stopped && invalid.edges.count == 4)
    }
    audit.advance("takeover")
    audit.receive(down: true, ns: 300, point: point, width: 1200, height: 800)
    precondition(audit.stopped && audit.edges.count == 4)
    print("Synthetic checks passed")
  }
}
