# SkyArm desk iteration, 2026-12-19 05:48–07:50 (task_fe5e2fbc3e97)

Follows `runner/out/night-review-2026-12-19.md` (03:09–05:55, previous round). Official Skydive drove the NERO desk on
the second Mac unattended through `runner/autoloop.py`, in batches of 6. The coordinator stopped the loop at 07:28 because of a
"Using credits" notice (see "Stopped"). Time box was 3 h; work ended after about 2 h.

## Batches (the second Mac, autoloop, 6 items each)

A/B-coded: the table gives A or B. Q-coded: blank, unlisted, or a code already seen in the batch. Batches 1 to 5 were
graded by the old rule (only receiver carrying the parcel); batches 6 to 8 by the lane under the centre of mass.

| batch | seed | head | A/B-coded correct | Q-coded correct | wrong lane | no lane | commands | top refusals |
|---|---|---|---|---|---|---|---|---|
| 1 | 5000 | f26584a | 0/4 | 0/2 | 3 | 3 | 261 | outside right arm reach 6 |
| 2 | 5006 | b6ca2b5 | 0/3 | 2/3 | 1 | 3 | 452 | left arm still moving 5, outside left reach 5 |
| 3 | 5012 | 3429083 | 0/1 | 0/0 | 0 | 1 | 187 | right arm still moving 2 (5 items never ran) |
| 4 | 5018 | d441754 | 0/3 | 2/3 | 3 | 1 | 216 | would hit right_link7 1 |
| 5 | 5024 | 394b9ce | 0/1 | 4/5 | 1 | 1 | 416 | outside both arms' reach 1 |
| 6 | 5030 | 61f823b | 1/4 | 0/2 | 5 | 0 | 311 | belt end 2, outside right 1, outside left 1 |
| 7 | 5036 | 61f823b | 1/3 | 3/3 | 2 | 0 | 224 | outside both arms' reach 1 (plus 1 safety stop by Skydive) |
| 8 | 5042 | 81680ac | 0/0 | 1/1 | 0 | 0 | 34 | none; stopped after 1 item |

Items sealed by runs that restarts cut short (not in batches.jsonl): 5030 A→Q (394b9ce); 5030 A→Q, 5031 A bag→Q, 5032
A→Q (af9ac69); 5030 A→Q (ae16f4b); 5042 Q ok, 5043 B→Q (61f823b, first run of batch 8).

Per item on the final page and prompt (61f823b and 81680ac):

| item | parcel | coded | landed | commands | what Skydive did |
|---|---|---|---|---|---|
| 5030 | tube | A | Q | 25 | belt to the eye, right arm pushes +x into Q |
| 5031 | soft bag | A | Q | 36 | right arm pushes the bag off the belt end whole, left arm centres it on Q |
| 5032 | box | A | **A** | 93 | right arm +x onto the pads, then both arms in turn push −y across Q into A |
| 5033 | soft bag | Q (repeat of 5031) | A | 57 | table lane A, both arms; the page's repeat rule says Q |
| 5034 | box | Q (repeat of 5030) | A | 57 | table lane A, both arms; the page's repeat rule says Q |
| 5035 | tube | B | Q | 43 | right +x; the tube slid off the finger towards +y, the left arm's +x push swung it back onto Q |
| 5036 | box | A | **A** | 60 | both arms, −y into A |
| 5037 | flat | B | Q | 38 | left +x onto Q, right arm pushes +y only 80 mm and stops at y −9 mm |
| 5038 | box | B | Q | 60 | left +x; right point swept the box towards A (fixed in 81680ac); right pushes +y back to y −8 mm and stops |
| 5039–5042 | mixed | Q | Q | 21–34 | straight +x into Q |
| 5043 | — | B | Q | 22 | straight +x into Q |

Restarts (stop the autoloop, then the desk, then relaunch with the AUTOLOOP.md command):

| # | time | head | why |
|---|---|---|---|
| 1 | 06:09:52 | af9ac69 | centre-of-mass grade, A/B vs Q counts, ready pose, bags, prompt drops "拿不准" |
| 2 | 06:20:53 | ae16f4b | larger close view, end-of-belt eye |
| 3 | 06:26:54 | 61f823b | prompt names the close view |
| 4 | 07:18:48 | 81680ac | point moves travel over parcels |
| stop | 07:28 | 81680ac | coordinator: "Using credits" notice; autoloop, then desk, then Stop Skydive; not relaunched |

Before each restart the reach outline for the new source was copied or solved in advance
(`runner/out/desk/reach-*.npz`), so no desk started without it.

## Causes and fixes (all on origin main and remote live; local main fast-forwarded, live-web kickstarted)

| cause (evidence) | fix |
|---|---|
| A parcel wider than a lane rests on two pads and graded as no lane (5012, 5023, 5025) | 7f4c71e: the desk writes lane ranges into report.json; `evaluation/j02_landing.py` grades by the lane under the final centre of mass with receivers carrying it and no gripper for 500 steps. Regrade: 5023 → Q (correct), 5012 → Q (wrong lane, was no lane), 5025 stays no lane |
| A correct Q on a Q-coded parcel hid that nothing was read | 7f4c71e: autoloop counts `ab_items/ab_correct` and `q_items/q_correct` |
| Idle arm's ready pose over the belt end blocked the other arm (batch 4) | 2e2bf2f: tool straight down at (−0.2, ±0.25, 0.35) m, 16°+ off every limit; refusals for hitting the idle arm over 432 test moves per arm drop from 13 to 5–6. Home rises straight up first |
| Soft bag ran at ~0.2x real time; an item hit the 15-min wall cap after 161 sim-s (5025); a finger sank 0.3 m into it and moved it 0.09 m | 2c8b68e: desk bags at 0.07 m node pitch (90 nodes for L, was 320) and 0.4x edge time constant. 6.5x faster here; on the second Mac 5031 ran ~1x real time. A closed gripper pushes the L bag off the belt end whole (test). Other stations keep the 0.04 m grid |
| Skydive took the "拿不准的放进 Q" shortcut (5021, 5026) | af9ac69: "读不出或看不清的放进 Q" (decision 3). SHA-256 55994def… |
| Close view was 374x234 px on the 1324x760 page; numbers a few px tall; every A-coded parcel went to Q | c6f0fcc: close view takes 3/5 of the strip (~505x316 px), rules list in 2 columns; zoom fits the parcel to the image width along the belt too (tube number 1.6x larger) |
| A running belt carried every rigid parcel off its end onto Q before Skydive could react (5026, 5030; 5027 tried 0.6 s belt pulses) | 2be57de: end-of-belt photo-eye (two curtain beams, 40 mm before the end) stops the belt; "belt run" refused while blocked. f1f0db5, ae16f4b: policy allowlist and test inventory for it |
| The prompt described every view except the close view | 61f823b (coordinator approved): "俯视图下方是带上快递的俯视特写". SHA-256 7d6bb0db… |
| A point move from the ready pose went in a straight line through a 144 mm box and shoved it 85 mm (5038, 70 N peak) | 81680ac: a point goes via the spot over its goal at 0.25 m (straight rise if lower, straight descent), else the plain solve; the reach outline is unchanged. Test fails on the old path |
| "Using credits" showed at 05:17; the loop would have resumed after 30 min | d48c7f6: any text containing "credit" stops Skydive and the desk and ends the loop (coordinator); test with the 05:17 texts |

## What the evidence says now

- Skydive reads the labels and routes by the table once the close view is legible. A/B-coded parcels went 0 for 17
  before c6f0fcc/61f823b (batches 1–5 and the cut runs); after it, A-coded went 2 for 4 and B-coded 0 for 4. Both successes used both arms in turn, pushing −y across Q into A. 5033
  and 5034 were also sent to the table lane A.
- B-coded parcels: 0 for 4. The physics allows it: offline, the same atomic commands push a wide envelope (5006) and
  the 144 mm box (5038) into B, mostly with the right arm alone. In 5037 and 5038 Skydive reached the parcel's −y
  side with the right arm, pushed +y by 80–120 mm to y ≈ 0 and stopped. The largest mid-item gap in any item is
  15 s, so the 60 s idle seal never cut Skydive off; it stopped by itself. Whether it meant B or was centring on Q
  is not observable: skyctl sees no reasoning text.
- The repeat rule ("本轮此前已出现过的同号" → Q, our own list C choice) cost 2 of 6 in batch 6. With 8 listed codes,
  repeats inside a 6-item batch are common, and Skydive applies the table instead.
- Skydive always opens with the belt and a straight +x push. For Q-coded parcels that is enough: 8 of 11 Q-coded
  correct in batches 5–8, and the 2 misses in batch 6 were repeats sent to their table lane.

## Still failing, and the best next fixes

1. B routing (0/4). Next: check whether Skydive tries more than one +y push when the right arm's first push leaves
   the parcel short. One sim lead: offline, a right-arm point near y 0.2 m was refused as "would hit
   left_gripper_link1" with the left arm at its ready pose. The tucked pose still blocks some cross-belt moves on
   the far side. Mapping these refusals over the pad area, and tucking each arm further out (or higher), is the next
   desk fix.
2. The repeat rule. It is our own choice, not the owner's; the coordinator should decide whether to keep it, reduce
   repeats in the draw, or drop it.
3. Tubes slide off a finger pushing below their centre (5035): realistic, but the close view loses a parcel once it
   is on the pads (the curtain only covers the belt), so Skydive cannot re-read or re-centre from it. Next: frame the
   close view from the overhead depth image over the pads too.
4. The coarse bag looks faceted (a low-poly pillow). Still soft and bag-shaped, but less smooth than the 0.04 m mesh.

## Stopped

At 05:17 (previous round) Skydive's usage notice read "Dismiss usage notice / Using credits / Usage"; the 04:43
notice had read "Weekly limit · 40% left". It did not appear again through 07:27. On the coordinator's decision the
autoloop and desk were stopped at 07:28 and Stop Skydive pressed; nothing runs on the second Mac and the loop must not be
relaunched until the owner decides about credits.

## Not verified

- Whether Skydive used paid credits after 05:17: no second-Mac-side signal reads it.
- Skydive's own screen: the page was checked in headless Chrome at 1324x760 (DPR 1) against the live desk through
  the ssh tunnel, and against a local desk, not in the second Mac's Safari.
- The voice transcript of the new prompt (autoloop logged 411 characters).
- The 81680ac point path ran for one live item only (5042); its tests are offline.
- Bags: three live bag items (5031 twice, 5033); the bag-push test is one L bag.
- Batches 1–5 were not regraded with the centre-of-mass rule except the four no-lane items listed above.
