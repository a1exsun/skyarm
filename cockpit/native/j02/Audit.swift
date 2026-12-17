import CryptoKit
import Foundation

struct Panel {
  let root: String
  init?(_ value: String) {
    guard let port = UInt16(value), port >= 1024, String(port) == value else { return nil }
    root = "http://127.0.0.1:\(port)/"
  }
  func permits(_ request: URLRequest, initial: Bool, main: Bool, download: Bool) -> Bool {
    initial && main && !download && request.httpMethod == "GET"
      && request.url?.absoluteString == root
  }

  static let policy =
    "default-src 'none'; script-src 'self'; style-src 'self'; connect-src 'self'; img-src 'none'; "
    + "frame-src 'none'; worker-src 'none'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'"

  func accepts(_ response: HTTPURLResponse) -> Bool {
    response.url?.absoluteString == root && response.statusCode == 200
      && response.mimeType == "text/html"
      // Pinned J02 template with its single session placeholder replaced by 32 ASCII bytes.
      && response.value(forHTTPHeaderField: "Content-Length") == "2715"
      && response.value(forHTTPHeaderField: "Cache-Control") == "no-store"
      && response.value(forHTTPHeaderField: "Cross-Origin-Resource-Policy") == "same-origin"
      && response.value(forHTTPHeaderField: "X-Content-Type-Options") == "nosniff"
      && response.value(forHTTPHeaderField: "Content-Disposition") == nil
      && response.value(forHTTPHeaderField: "Content-Security-Policy") == Self.policy
  }

  var rules: String {
    let prefix = root.replacingOccurrences(of: ".", with: "[.]")
    let paths = [
      "$", "j02[.]js$", "j01[.]css$", "state$", "review$", "[1-9][0-9]*/rgb$",
    ]
    func rule(_ filter: String, _ action: String) -> String {
      #"{"trigger":{"url-filter":"\#(filter)","url-filter-is-case-sensitive":true},"action":{"type":"\#(action)"}}"#
    }
    return "["
      + ([rule(".*", "block")] + paths.map { rule("^" + prefix + $0, "ignore-previous-rules") })
      .joined(separator: ",") + "]"
  }
}

struct Registration: Encodable {
  enum CodingKeys: String, CodingKey {
    case window, session, commitments
    case registeredNS = "registered_ns"
    case expiresNS = "expires_ns"
  }
  let window, session: String
  let registeredNS, expiresNS: Int64
  let commitments: [String]

  static func pinned(_ line: String, now: Int64) -> Self? {
    func hex(_ value: String, _ size: Int) -> Bool {
      value.utf8.count == size
        && value.utf8.allSatisfy { (48...57).contains($0) || (97...102).contains($0) }
    }
    let p = line.components(separatedBy: " ")
    guard (6...35).contains(p.count), hex(p[0], 16), hex(p[1], 16),
      p[0] != p[1], let start = Int64(p[2]), let end = Int64(p[3]),
      start >= 0, start < now, now < end, hex(p[4], 64)
    else { return nil }
    let values = Array(p.dropFirst(5))
    guard values.allSatisfy({ hex($0, 64) }), Set(values).count == values.count else { return nil }
    let reg = Self(
      window: p[0], session: p[1], registeredNS: start, expiresNS: end, commitments: values)
    let encoder = JSONEncoder()
    encoder.outputFormatting = .sortedKeys
    guard let data = try? encoder.encode(reg),
      SHA256.hash(data: data).map({ String(format: "%02x", $0) }).joined() == p[4]
    else { return nil }
    return reg
  }
}

struct Click: Encodable {
  let seq: Int
  let ns: Int64
  let window: String
  let item: Int
  let commitment: String
  let target: [Int]
}

// A supervised pipe carries one pinned line, then exactly one terminal instruction.
enum Supervision {
  case open, finish, abort

  static func accept(_ line: String?, audit: inout Audit?, ready: Bool, now: Int64) -> Self {
    if let current = audit {
      guard line == "finish", ready, !current.stopped, current.edges.last?.down != true,
        now < current.registration.expiresNS
      else {
        audit?.stop()
        return .abort
      }
      return .finish
    }
    guard !ready, let line, let registration = Registration.pinned(line, now: now),
      registration.commitments.count == 1
    else { return .abort }
    audit = Audit(registration)
    return .open
  }
}

struct Edge: Encodable {
  enum CodingKeys: String, CodingKey {
    case order, down, ns, target, item, viewport
    case clickSeq = "click_seq"
  }
  let order: Int
  let clickSeq: Int
  let down: Bool
  let ns: Int64
  let target: [Int]
  let item: Int
  let viewport: [Int]
}

struct Audit: Encodable {
  let registration: Registration
  let `operator` = "unverified"
  private(set) var edges = [Edge]()
  private(set) var clicks = [Click]()
  private(set) var item = 1
  private(set) var stopped = false

  init(_ registration: Registration) { self.registration = registration }
  mutating func stop() { stopped = true }

  mutating func advance(_ line: String) {
    guard !stopped, line == "next \(item + 1)", item < registration.commitments.count,
      clicks.last?.item == item, edges.last?.down == false
    else { return stop() }
    item += 1
  }

  static func point(_ x: Double, _ y: Double, _ width: Double, _ height: Double) -> [Int]? {
    guard width.isFinite, height.isFinite, x >= 0, y >= 0, x < width, y < height else { return nil }
    return [min(1023, Int(x / width * 1024)), min(1023, Int(y / height * 1024))]
  }

  mutating func receive(down: Bool, ns: Int64, point: [Int]?, width: Double, height: Double) {
    guard !stopped, edges.count < 8192, let point,
      point.count == 2, point.allSatisfy({ (0...1023).contains($0) }),
      let w = Int(exactly: width), let h = Int(exactly: height), w > 0, h > 0,
      ns > (edges.last?.ns ?? registration.registeredNS), ns < registration.expiresNS
    else { return stop() }
    let expected = !(edges.last?.down ?? false)
    let viewport = [w, h]
    let sameSize = down || edges.last?.viewport == viewport
    edges.append(
      Edge(
        order: edges.count + 1, clickSeq: clicks.count + 1,
        down: down, ns: ns, target: point, item: item, viewport: viewport))
    guard down == expected, sameSize else { return stop() }
    if !down {
      clicks.append(
        Click(
          seq: clicks.count + 1, ns: ns, window: registration.window, item: item,
          commitment: registration.commitments[item - 1], target: point))
    }
  }
}
