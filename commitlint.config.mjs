import { execFileSync } from "node:child_process";

// Owner-approved (2026-12-18, docs/checks.md): these messages run past 100 characters. The first three headers would
// break the commit SHAs sealed by both J02 blind runs (42cba24 included) if rewritten; a970c9e's body was pushed by a
// parallel worker's pull --rebase before it was rewrapped. They are exempt by full SHA and nothing else.
const EXEMPT = [
  "e178e545e4e57db9bad1e7289ae2c9cc00fe491f",
  "0ecd20889a76e25569ffc3a527ea32cc649ad4fd",
  "0490e8e241e6f729c5730d78d210d18da0342990",
  "a970c9ec9ff0e19a0d51abac33040a3e1bae3171",
];
// commitlint passes ignores only the message, so a message is skipped only while no other commit on the checked
// history carries the same one; a copy anywhere else fails the gate here instead of riding the exemption.
const git = (...args) => execFileSync("git", args, { cwd: process.env.SKYARM_REPO || process.cwd(), encoding: "utf8" });
const exempt = new Map(EXEMPT.map((sha) => [git("log", "-1", "--format=%B", sha).trimEnd(), sha]));
for (const entry of git("log", "--format=%x01%H%x00%B", process.env.SKYARM_REV || "HEAD")
  .split("\x01")
  .slice(1)) {
  const [sha, message] = entry.split("\0");
  const owner = exempt.get(message.trimEnd());
  if (owner && owner !== sha) throw new Error(`commit ${sha} reuses the exempt message of ${owner}`);
}

export default { extends: ["@commitlint/config-conventional"], ignores: [(message) => exempt.has(message.trimEnd())] };
