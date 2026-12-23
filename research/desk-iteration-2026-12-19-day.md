# SkyArm desk iteration, 2026-12-19 07:30–08:30 (task_5e5b28b19b66), offline only

Follows `research/desk-iteration-2026-12-19-morning.md` (f2d75bd). Skydive was not run. The autoloop has been
stopped since 07:28 over the "Using credits" notice, and nothing was launched on the second Mac. The second Mac was used over ssh only
to copy three sealed archives (5035, 5037, 5038) and the reach grid, and for git. All checks ran on this Mac:
MuJoCo, headless Chrome at 1324x760 with DPR 1, no windows.

## 1. Repeat rule dropped (coordinator decision)

47299cd. The page rule now reads "空白、读不清、有多个不同单号、未列单号，均送 Q。只有实际送到 Q 才算隔离。"
`runner/desk.expected` grades a repeated code by the table, and the desk no longer tracks codes it has seen. The
prompt never mentioned the rule, so the prompt and its SHA-256 (7d6bb0db…) are unchanged. 3ad7d45 adds a note on
this to AUTOLOOP.md. Test: `runner.test_desk` rules test (listed codes go to their lane, blank and unlisted to Q).

## 2. B routing: what Skydive saw in 5037 and 5038

Method: 03d5312 adds `runner/desk_replay.py`. It replays an archive's logged commands at their sim times from the
same seed, then serves the page frozen at a chosen time. I ran it at 8d3893e, the head those items ran on. The
replay reproduces 5037's archived final position to the millimetre: (0.313, 0.005, 0.016). 5038 at 186.1 s, after
its last push, is at (0.386, −0.015, 0.072), against the archived final (0.385, −0.016, 0.072). Continuation checks loaded
that replayed state into HEAD's desk.

| finding | evidence |
|---|---|
| The code was legible when Skydive decided | 5038's close view at the belt end shows SA95958353 sharp and upright. 5037's SA63076883 is printed sideways near a corner but readable. `61f823b-5038-belt-end.png`, `61f823b-5037-belt-end.png` |
| Both B parcels were left centred in Q, by Skydive's choice | 5037 final y +0.005 and 5038 final y −0.016 (Q is centred on y 0). The last +y jogs were 20 mm steps about 5 s apart, then a −y retreat and home. Skydive watched and stopped. `61f823b-5037-stop.png`, `61f823b-5038-stop.png` |
| The next useful push was neither refused nor blocked | From 5037's stop state, 14 more +y 20 mm jogs of the same right arm were all accepted and moved the flat's centre to y 0.207 (B). From 5038's stop state: home, a click 40 mm off the box's −y side at x 0.40, z −20 twice, then +y 20 mm 16 times. The box centre reached y 0.247 (B) and nothing was refused. |
| The idle arm at its ready pose blocks nothing over the pads | I mapped point moves from the ready pose for each arm over x 0.15–0.70, y ±0.55 on a 5 cm grid: 141 reached, 134 out of reach, 1 pad-edge refusal per arm, and no "would hit" against the other arm. Last round's "would hit left_gripper_link1" lead does not reproduce. |
| The overview at 8d3893e was legible but faint | Lane outlines were 2 px at alpha 120 at 1280 px, about 1 px on the page. Letters sat at lane centres, under any parcel centred there. The Q/B boundary shows as the pad gap. The orange reach edge runs just below it over the upstream pads. |
| The close view lost the parcel once it left the belt | With nothing under the curtain, the view rested on Q's centre and had no lane marks. A parcel pushed towards B slides out of it. The view also framed whatever blocked the curtain: in a 5038 replay at HEAD (before the fix), the right forearm over the belt took the view, which showed an empty pad marked A while the box sat on the Q/B gap. |

Fix, a679c62: the close view frames the parcel's own outline (its geoms' boxes, or a bag's nodes) wherever the
parcel is, and draws each lane's outline and name over it. On the overview, lane names move to each lane's
downstream end with a dark outline, and the outlines are brighter (3 px, alpha 200). The caption reads
"快递特写 · 白框 各道". No routing hints, no parcel-centre marker, no decoded text. Tests: a box pushed wholly onto
the pads by atomic clicks keeps the close view on it (the old framing stayed at x 0.41, 0.15 m off), and the close
view draws both edges of the Q/B gap. A soft bag (5025) is framed centred on it at distance 0.51.

Screenshots (real renders, page at 1324x760, in `research/desk-b-routing-2026-12-19/`):

- `61f823b-5037-belt-end.png`, `61f823b-5038-belt-end.png`: the page Skydive had when it decided (old page).
- `61f823b-5037-stop.png`, `61f823b-5038-stop.png`: where Skydive stopped, B parcels centred in Q (old page).
- `head-5037-stop.png`, `head-5038-stop.png`: the same states on the new page.
- `head-5037-boundary.png` (flat centre y 0.190) and `head-5038-boundary.png` (box centre y 0.195): parcels on the
  Q/B boundary (y 0.1925) after the continuation pushes, new page. Both views show the gap's two white edges through
  the parcel, with B above and Q below. Continuation states start a fresh history, so the result rows are empty.

Offline B proof, e5a0f68 (`sim.test_nero_desk.Grade.test_b_coded_box_tube_and_flat_are_pushed_into_lane_b`). These
are the three B-coded items Skydive left in Q, run from the start with clicks a person would make. The belt runs to
the eye. Closed fingers push +x onto the pads with either arm. Then the right arm and the left arm in turn push +y
from the parcel's −y side until it lies wholly in B or the arm's reach ends. Graded by `evaluation/j02_landing.py`.

| seed | parcel | final centre (m) | grade | arm-arm / arm-structure contact |
|---|---|---|---|---|
| 5038 | box 371x273x143 mm | (0.389, 0.401) | B | 0 / none |
| 5035 | tube 252 mm, Ø81 mm | (0.141, 0.271) | B | 0 / none |
| 5037 | flat 321x272x32 mm | (0.360, 0.380) | B | 0 / none |

One physical limit shows up here and is real, so it stays: the stock gripper body is 164 mm along its closing line
(x at yaw 0). A tool clicked 50 mm behind a 143 mm box puts the body on the box's top, so the x push starts
0.10 m back. Skydive's own 5038 click (−460, 54) was already that far back.

What the evidence says: Skydive read the B codes, and could have pushed into B with the arm it was using. It
stopped with the parcel centred in Q both times, which is what it does with Q-coded parcels. Why is not observable
(skyctl sees no reasoning text). One untested candidate is the prompt's "带的末端前方是 A、B、Q 三条接收道": it lists
the lanes A, B, Q, while the screen shows B, Q, A from top to bottom, so B could be read as the middle lane. I did
not change the prompt; the coordinator should decide.

## 3. Rest of the open list

| item | state |
|---|---|
| Close view loses a parcel on the pads (open item 3) | fixed, a679c62 |
| Idle-arm refusals over the pads (open item 1, sim lead) | mapped, none (table above) |
| Repeat rule (open item 2) | dropped, 47299cd |
| Coarse bag looks faceted (open item 4) | not done |

## Commits (all on origin main and remote live)

| commit | what |
|---|---|
| 47299cd | fix(runner): keep a repeated code in its table lane |
| a679c62 | fix(runner): frame the close view on the parcel and mark the lanes on it |
| 03d5312 | feat(runner): replay a sealed desk item and serve its frozen panel |
| e5a0f68 | test(sim): push B-coded box, tube and flat into lane B with atomic clicks |
| 3ad7d45 | docs(runner): note the dropped repeat rule in AUTOLOOP.md |

Gates: `scripts/check.sh static` ok (py, web, sh, swift, text, boundaries, policy, html, research, commits,
negatives). `runner.test_desk` 11 ok. `SKYARM_RUN_SIM=1 sim.test_nero_desk.Grade` 6 ok (76 s).

## To test with Skydive once the loop resumes

1. B-coded routing on the new close view: `ab_items`/`ab_correct` in `batches.jsonl`, B separately from A. If B
   parcels still end centred in Q, the next lever is the prompt's lane order (coordinator's call), not the sim.
2. Repeated codes are now graded by the table: check that repeats Skydive sends to their table lane count as correct.
3. The close view following a parcel across lanes, live on the second Mac's own browser at 1324x760 (only headless Chrome
   here). Also check that the arms no longer take over the view.
4. The prompt still calls the close view "带上快递的俯视特写" (the parcel on the belt). It now also follows the
   parcel on the pads. The wording is close enough that I left the prompt alone; changing it means a new SHA-256 and
   the coordinator's approval.

## Not verified

- Skydive's reasoning: whether it meant Q or misidentified the lane.
- The new page on the second Mac itself. The second Mac's checkout is fast-forwarded but no desk was started.
- The faceted bag look.
- 5035's replay was used only for an on-belt render, not checked against its archive.
