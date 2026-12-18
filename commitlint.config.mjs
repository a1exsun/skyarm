import { execFileSync } from "node:child_process";

// Owner-approved (2026-12-18, docs/checks.md): these messages run past 100 characters. The first three headers would
// break the commit SHAs sealed by both J02 blind runs (1e82081 included) if rewritten; e9614e0's body was pushed by a
// parallel worker's pull --rebase before it was rewrapped. They are exempt by full SHA and nothing else.
const EXEMPT = [
  "c11f97bbd753fc3b66632ca68ef9ee7780d00e94",
  "f40b3a51c74df083e2682c8afb8fdad1f768b9eb",
  "bc5c39598eef97347795ccb73205e665762e7390",
  "e9614e0ec77f583297432fcf24971134f3c12094",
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
