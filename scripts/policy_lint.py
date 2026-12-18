"""Executable policy from docs/architecture/0001-parcel-cell.md section 10, plus first-party dependency isolation.

B1  policy and skill modules and station decisions do not read simulator truth or injected fault flags. Policy
    modules also do not touch plant handles (.sim, .parcels, .seal, .truth).
B2  no module writes object state or the sim clock, resets, copies or integrates into the state, or welds/connects.
B4  no module changes physics model parameters at run time (gravity, friction, gravcomp, collision masks, ...).
B8  a paused, non-continuous or invalid batch reports no throughput (data check on batch directories).
D1  no first-party code imports or puts on sys.path anything under research/ (third-party clones).
D2  first-party imports stay inside one environment (root MVP vs sim/perception/telemetry vs stdlib-only tools);
    policy-role modules import only policy-role modules and no simulator package.
    Only runner/segment.py may import FaultHook from evaluation.faults outside evaluation/.
D3  every third-party import is declared by the importing file's environment.

Exemptions are one line each, on the reported line, with a reason after `--`:
  `# policy: allow B2|B4 init -- ...`     inside an init or reset function of a plant-role file
  `# policy: allow B2|B4 private -- ...`  private MjData/MjModel copy (IK, planning, rendering), plant or audit
  `# policy: allow B1|B2|B4 audit -- ...` in an audit-role file
A malformed, misplaced or unused exemption is itself an error. docs/checks.md lists what static rules cannot see.

Usage: python3 -I scripts/policy_lint.py FILE...      static rules on .py and MJCF .xml files (repo-relative paths)
       python3 -I scripts/policy_lint.py --batch DIR [REPORT...]  B8 on one batch directory and its reports
"""

import ast
import hashlib
import io
import json
import math
import posixpath
import re
import sys
import tokenize
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
WRITES = {"qpos", "qvel", "xfrc_applied", "qfrc_applied", "eq_active", "mocap_pos", "mocap_quat"}
WRITES |= {"xpos", "xquat", "xmat", "geom_xpos", "geom_xmat", "site_xpos", "site_xmat", "flexvert_xpos"}
TRUTH = WRITES | {"xipos", "ximat", "xanchor", "xaxis"}
TRUTH |= {"subtree_com", "cvel", "cacc", "cfrc_int", "cfrc_ext", "sensordata", "contact"}
PRIVATE_LABELS = {"label", "labels", "private_label", "private_labels", "hidden_label", "label_truth", "true_label"}
PRIVATE_FIELDS = {
    *PRIVATE_LABELS,
    "leak_extra",
    "supply",
    "air_cut",
    "leak",
    "faults",
    "fault_kind",
    "support_fault",
    "truth",
    "parcels",
    "seal",
}
PLANT_HANDLES = {"sim", "parcels", "seal", "truth"}  # first-party objects that carry truth; policy never touches them
# Runtime physics model parameters: changing them mid-run makes grasps or drops easier (gravity off, friction x10).
MODEL_WRITES = {"gravity", "geom_friction", "pair_friction", "body_gravcomp", "geom_contype", "geom_conaffinity"}
MODEL_WRITES |= {"ccd_tolerance", "ccd_iterations", "solver", "jacobian"}
MODEL_WRITES |= {"geom_priority", "body_mass", "geom_solref", "geom_solimp", "geom_margin", "geom_gap", "eq_data"}
MODEL_WRITES |= {"eq_obj1id", "eq_obj2id", "eq_type", "disableflags", "enableflags"}
# Overwrite, reset or copy the whole integrator state: a teleport unless it is init, replay or a private copy.
STATE_SETTERS = {"mj_setState", "mj_resetData", "mj_resetDataKeyframe", "mj_resetDataDebug", "mj_copyData"}
ARG_WRITERS = {"mj_integratePos", "mj_applyFT", "mj_normalizeQuat"}  # write into an array passed as an argument
INPLACE = {"fill", "put", "itemset", "setfield", "__setitem__"}
INIT_FUNC = re.compile(r"_*(init|initial|initialize|reset)(_\w*)?")
# First match wins. Anything unlisted is "policy", the strictest role, until it is classified here. A file is
# listed by exact path only after its code was read; directory grants exist only for telemetry/ and tools.
CLICK = "evaluation/click_audit.py"
CLICK_TEST = "evaluation/test_click_audit.py"
ARM = "sim/nero.py"
FOREGROUND_TEST = "runner/test_nero_foreground.py"
FOREGROUND = "runner/nero_foreground.py"
SOFT_AUDIT_TEST = "validation/test_soft.py"
SOFT_AUDIT = "validation/soft.py"
HANDOVER_VERIFY_TEST = "telemetry/test_handover_replay.py"
HANDOVER_VERIFY = "telemetry/handover_replay.py"
SUPERVISOR_TEST = "runner/test_nero_supervisor.py"
SESSION = "runner/nero_session.py"
SUPERVISOR = "runner/nero_supervisor.py"
JOIN_SCORE = "sim/nero_integrated_score.py"
TAIL = "sim/feed_tail.py"
TAIL_TEST = "sim/test_feed_tail.py"
JOIN_PLAN = "sim/nero_integrated.py"
JOIN_RUN = "sim/nero_integrated_trial.py"
JOIN_TEST = "sim/test_nero_integrated.py"
RACK_TEST = "sim/test_nero_index.py"
RACK = "sim/nero_index.py"
F01_CAPTURE = "perception/f01_capture.py"
F01_SCORE = "perception/f01_score.py"
FEED_READ = "perception/feed_read.py"
FEED_READ_TEST = "perception/test_feed_read.py"
H03_SCORE = "perception/h03_score.py"
H03_PREDICT = "perception/h03_predict.py"
H03_CAPTURE = "perception/h03_capture.py"
TOP_TEST = "perception/test_top_read.py"
TOP_READ = "perception/top_read.py"
INLET_SCORE = "sim/feed_transfer_score.py"
INLET_RUN = "sim/feed_transfer_trial.py"
INLET_TEST = "sim/test_feed_transfer.py"
INLET = "sim/feed_transfer.py"
BAG_NATIVE = "sim/nero_soft_grip_native.py"
BAG_NATIVE_TEST = "sim/test_nero_soft_grip_native.py"
BAG_PROBE = "sim/nero_soft_grip_probe.py"
BAG_PROBE_TEST = "sim/test_nero_soft_grip_probe.py"
SOFT_RUN_TEST = "sim/test_nero_soft_grip_trial.py"
SOFT_SCORE = "sim/nero_soft_grip_score.py"
SOFT_RUN = "sim/nero_soft_grip_trial.py"
TRANSFER_VERIFY_TEST = "telemetry/test_transfer_replay.py"
TRANSFER_VERIFY = "telemetry/transfer_replay.py"
HANDOVER_RUN_TEST = "sim/test_nero_handover_trial.py"
HANDOVER_RUN = "sim/nero_handover_trial.py"
SOFT_TEST = "sim/test_nero_soft_grip.py"
SOFT = "sim/nero_soft_grip.py"
INTERACTIVE_TEST = "runner/test_nero_interactive.py"
INTERACTIVE = "runner/nero_interactive.py"
REALTIME_TEST = "telemetry/test_realtime_replay.py"
REALTIME = "telemetry/realtime_replay.py"
TRANSFER_TEST = "sim/test_nero_transfer.py"
TRANSFER = "sim/nero_transfer.py"
RAIL_SCORE = "sim/feed_rail_score.py"
HANDOVER_TEST = "sim/test_nero_handover.py"
P03 = "sim/nero_pick_p03.py"
HANDOVER = "sim/nero_handover.py"
RAIL_TEST = "sim/test_feed_rail.py"
RAIL = "sim/feed_rail.py"
LAYERS_TEST = "sim/test_nero_pick_layers.py"
LAYERS = "sim/nero_pick_layers.py"
RECTIFY_SCORE = "perception/under_rectify_score.py"
RECTIFY_TEST = "perception/test_under_rectify.py"
RECTIFY = "perception/under_rectify.py"
D01_SCORE = "sim/feed_drum_score.py"
DRUM_BATCH_TEST = "sim/test_feed_drum.py"
DRUM_BATCH = "sim/feed_drum.py"
PICK_VERIFY_TEST = "telemetry/test_pick_replay.py"
PICK_VERIFY = "telemetry/pick_replay.py"
UNDER_SCORE = "perception/under_score.py"
UNDER_SCAN = "perception/under_scan.py"
OPTICS_TEST = "perception/test_under_optics.py"
OPTICS = "perception/under_optics.py"
UNDER = "perception/under_capture.py"
STATION_TEST = "runner/test_nero_station.py"
CLIENT = "runner/nero_client.py"
STATION = "runner/nero_station.py"
PICK_AUDIT_TEST = "validation/test_pick.py"
PICK_AUDIT = "validation/pick.py"
J_GATE = "cockpit/j01_gateway.py"
J_GATE_TEST = "cockpit/test_j01_gateway.py"
PRINT_PLAN = "sim/nero_printed.py"
PRINT_RUN = "sim/nero_printed_trial.py"
PRINT_CASE = "sim/test_nero_printed.py"
PRINT_SCORE = "sim/nero_printed_score.py"
DOCK = "sim/feed_dock.py"
DOCK_RUN = "sim/feed_dock_trial.py"
DOCK_SCORE = "sim/feed_dock_score.py"
DOCK_TEST = "sim/test_feed_dock.py"
FACE_AUDIT = "sim/nero_soft_grip_faces.py"
FACE_CASE = "sim/test_nero_soft_grip_faces.py"
STATIC_QUERY = "sim/nero_soft_grip_static.py"
STATIC_CASE = "sim/test_nero_soft_grip_static.py"
H_ANALYSIS = "sim/nero_handover_analysis.py"
H_ANALYSIS_TEST = "sim/test_nero_handover_analysis.py"
H04 = "sim/nero_handover_h04.py"
H04_CASE = "sim/test_nero_handover_h04.py"
PAIR_POLICY = "sim/feed_pair.py"
PAIR_RUN = "sim/feed_pair_trial.py"
PAIR_SCORE = "sim/feed_pair_score.py"
PAIR_CASE = "sim/test_feed_pair.py"
J02 = "cockpit/j02_gateway.py"
J02_TEST = "cockpit/test_j02_gateway.py"
OPERATOR = "sim/nero_operator.py"
STREAM = "sim/live.py"
STREAM_J02 = "sim/live_j02.py"
STREAM_MIX = "sim/live_mix.py"
STREAM_VIEW = "sim/live_view.py"
OPERATOR_TEST = "sim/test_nero_operator.py"
J02_STATION = "runner/j02_station.py"
J02_STATION_TEST = "runner/test_j02_station.py"
V4 = "runner/nero_v4.py"
V4_TEST = "runner/test_nero_v4.py"
H05 = "sim/nero_handover_h05.py"
H05_CASE = "sim/test_nero_handover_h05.py"
WAIT_RUN = "sim/nero_wait.py"
WAIT_CASE = "sim/test_nero_wait.py"
H05_RUN = "sim/nero_handover_h05_trial.py"
STRIP = "sim/feed_strip.py"
STRIP_TEST = "sim/test_feed_strip.py"
STRIP_BUILD = "sim/feed_strip_trial.py"
OBSERVE = "runner/nero_v4_observe.py"
OBS_CELL = "runner/nero_v4_cell.py"
OBS_TEST = "runner/test_nero_v4_observe.py"
STRIP_RUN = "sim/feed_strip_run.py"
STRIP_SCORE = "sim/feed_strip_score.py"
WAIT_MORE = "sim/nero_wait_more.py"
WAIT_MORE_TEST = "sim/test_nero_wait_more.py"
HINGE = "sim/nero_soft_grip_hinge.py"
HINGE_TEST = "sim/test_nero_soft_grip_hinge.py"
BLIND = "evaluation/nero_blind.py"
BLIND_TEST = "evaluation/test_nero_blind.py"
THREE = "evaluation/nero_three.py"
LANDING = "evaluation/j02_landing.py"
LANDING_TEST = "evaluation/test_j02_landing.py"
THREE_TEST = "evaluation/test_nero_three.py"
ISOLATED_RUN = "sim/feed_isolated_trial.py"
ISOLATED_SCORE = "sim/feed_isolated_score.py"
ISOLATED_CASE = "sim/test_feed_isolated.py"
H06 = "sim/nero_handover_h06.py"
H06_STATIC = "sim/nero_handover_h06_trial.py"
H06_TEST = "sim/test_nero_handover_h06.py"
PRIVATE_FIXTURE = "perception/private_fixture.py"
PRIVATE_CASE = "perception/test_private_fixture.py"
H06_RUN = "sim/nero_handover_h06_run.py"
H06_PREFIX = "sim/test_nero_handover_h06_run.py"
P01 = "perception/paper_read.py"
P01_CAPTURE = "perception/paper_capture.py"
P01_SCORE = "perception/paper_score.py"
P01_TEST = "perception/test_paper_read.py"
CUSTODY = "evaluation/nero_custody.py"
CUSTODY_TEST = "evaluation/test_nero_custody.py"
DUAL_SUP = "runner/j02_supervisor.py"
DUAL_CELL = "runner/j02_cell.py"
DUAL_TEST = "runner/test_j02_supervisor.py"
BRAKE = "sim/feed_brake.py"
BRAKE_TEST = "sim/test_feed_brake.py"
BRAKE_RUN = "sim/feed_brake_trial.py"
BRAKE_SCORE = "sim/feed_brake_score.py"
BEADS = "sim/nero_soft_grip_beads.py"
BEAD_TEST = "sim/test_nero_soft_grip_beads.py"
H07 = "sim/nero_handover_h07.py"
H07_CASE = "sim/test_nero_handover_h07.py"
COVERAGE = "perception/paper_coverage.py"
COVERAGE_TEST = "perception/test_paper_coverage.py"
ROUND_PLAN = "sim/nero_round.py"
ROUND_PLAN_TEST = "sim/test_nero_round.py"
H07_RUN = "sim/nero_handover_h07_run.py"
H07_RECORD_TEST = "sim/test_nero_handover_h07_run.py"
P02_READ = "perception/paper_recheck.py"
P02_MOUNT = "perception/paper_mount.py"
P02_TEST = "perception/test_paper_mount.py"
THREE_VERIFY = "telemetry/three_replay.py"
THREE_VERIFY_TEST = "telemetry/test_three_replay.py"
SLOPE = "sim/feed_slope.py"
SLOPE_CASE = "sim/test_feed_slope.py"
SLOPE_RUN = "sim/feed_slope_trial.py"
SLOPE_SCORE = "sim/feed_slope_score.py"
SLOPE_TEST = "sim/test_feed_slope_score.py"
HANDOFF = "runner/j02_compact.py"
PANEL_RUN = "runner/j02_panel.py"
HANDOFF_TEST = "runner/test_j02_compact.py"
PANEL_RUN_TEST = "runner/test_j02_panel.py"
COMPACT = "runner/j02_layout.py"
COMPACT_TEST = "runner/test_j02_layout.py"
ROUND_MOTION = "sim/nero_round_motion.py"
ROUND_RUN = "sim/nero_round_trial.py"
ROUND_MOTION_TEST = "sim/test_nero_round_motion.py"
ROUND_AUDIT = "sim/nero_round_audit.py"
OUTLINE = "perception/paper_outline.py"
OFFSET_MOUNT = "perception/paper_offset.py"
OUTLINE_TEST = "perception/test_paper_outline.py"
ROLL_QUERY = "sim/nero_soft_grip_roll.py"
ROLL_TEST = "sim/test_nero_soft_grip_roll.py"
BINDING = "telemetry/three_binding.py"
BINDING_TEST = "telemetry/test_three_binding.py"
PARALLAX = "sim/feed_parallax.py"
PARALLAX_TEST = "sim/test_feed_parallax.py"
H08 = "sim/nero_handover_h08.py"
H08_TEST = "sim/test_nero_handover_h08.py"
P03_READ = "perception/outline_read.py"
P03_CAPTURE = "perception/outline_capture.py"
P03_SCORE = "perception/outline_score.py"
P03_TEST = "perception/test_outline_trial.py"
IMPULSE = "sim/nero_soft_grip_impulse.py"
IMPULSE_TEST = "sim/test_nero_soft_grip_impulse.py"
H08_RUN = "sim/nero_handover_h08_run.py"
H08_RUN_TEST = "sim/test_nero_handover_h08_run.py"
FAN_RUN = "sim/feed_parallax_trial.py"
FAN_SCORE = "sim/feed_parallax_score.py"
FAN_TEST = "sim/test_feed_parallax_score.py"
RECEIPT_LOG = "telemetry/three_witness.py"
RECEIPT_CASE = "telemetry/test_three_witness.py"
YAW_PLAN = "sim/nero_round_yaw.py"
YAW_CASE = "sim/test_nero_round_yaw.py"
YAW_DRIFT = "sim/nero_round_drift.py"
ROLL_BRANCH = "sim/nero_soft_grip_branch.py"
ROLL_BRANCH_TEST = "sim/test_nero_soft_grip_branch.py"
BOUND_STATION = "runner/j02_bound.py"
BOUND_CASE = "runner/test_j02_bound.py"
P04_CAPTURE = "perception/flag_capture.py"
P04_SCORE = "perception/flag_score.py"
P04_TEST = "perception/test_flag_trial.py"
AXIAL = "sim/nero_round_parallel.py"
AXIAL_CASE = "sim/test_nero_round_parallel.py"
AXIAL_RUN = "sim/nero_round_parallel_trial.py"
AXIAL_AUDIT = "sim/nero_round_parallel_audit.py"
MJB_READ = "runner/j02_receive.py"
MJB_CASE = "runner/test_j02_receive.py"
MJB_PIPE = "telemetry/three_pipe.py"
MJB_CHILD = "telemetry/three_child.py"
MJB_PIPE_CASE = "telemetry/test_three_pipe.py"
CAPSULE_PROBE = "sim/nero_soft_grip_capsule.py"
CAPSULE_CASE = "sim/test_nero_soft_grip_capsule.py"
SCRIPT_INTENT = "cockpit/j02_policy.py"
SCRIPT_INTENT_CASE = "cockpit/test_j02_policy.py"
SHUTTLE = "sim/feed_shuttle.py"
SHUTTLE_TEST = "sim/test_feed_shuttle.py"
MIX_VIEWS = "sim/mix_views.py"
MIX_TRIAL = "sim/mix_trial.py"
MIX_FLOW = "sim/mix_flow.py"
MIX_TEST = "sim/test_mix_flow.py"
PANEL_VIEWS = "sim/panel_views.py"
PREVIEW = "runner/j02_preview.py"
PREVIEW_TEST = "runner/test_j02_preview.py"
LIVE_TEST = "cockpit/test_nero_live.py"
LIVE = "cockpit/nero_live.py"
PRINT_TEST = "perception/test_nero_print.py"
BOTTOM = "perception/nero_bottom.py"
OUTFEED_TEST = "sim/test_nero_outfeed.py"
SCAN_SCORE = "perception/nero_scan_score.py"
SCAN = "perception/nero_scan.py"
SCAN_CAM = "perception/nero_scan_capture.py"
PAPER = "perception/nero_print.py"
OUTFEED = "sim/nero_outfeed.py"
PICK_RUN = "sim/nero_pick_trial.py"
PICK_TEST = "sim/test_nero_pick.py"
PICK = "sim/nero_pick.py"
PB_TEST = "sim/test_pb_live.py"
PB_LIVE = "sim/pb_live.py"
PRESS_VERIFY_TEST = "telemetry/test_press_replay.py"
ARRIVAL_SCORE = "perception/arrival_score.py"
SHOT = "perception/arrival_capture.py"
PICKS = "perception/arrival_predict.py"
SELECT = "perception/belt_select.py"
SELECT_TEST = "perception/test_belt_select.py"
PANEL = "cockpit/nero_panel.py"
PANEL_TEST = "cockpit/test_nero_panel.py"
PRESS = "sim/nero_press.py"
PRESS_TEST = "sim/test_nero_press.py"
FILM = "render/j02_film.py"
REPLAY_FILM = "render/blind_j02.py"
REPLAY_SCENE = "render/blind_scene.py"
RAW = "render/nero_raw.py"
NERO_SCENE = "render/nero_scene.py"
RAW_TEST = "render/test_nero_raw.py"
REINTEGRATE = "telemetry/nero_replay.py"
PRESS_VERIFY = "telemetry/press_replay.py"
REINTEGRATE_TEST = "telemetry/test_nero_replay.py"
SENSE = "sim/feed_sense.py"
SENSE_TEST = "sim/test_feed_sense.py"
ARRIVAL = "sim/feed_trial.py"
CAMERA = "perception/belt_capture.py"
PREDICT = "perception/belt_predict.py"
POSE = "perception/belt_pose.py"
POSE_TEST = "perception/test_belt_pose.py"
SCORE = "perception/belt_score.py"
TRIAL = "sim/nero_trial.py"
ARM_TEST = "sim/test_nero.py"
NERO_AUDIT_TEST = "validation/test_nero.py"
CELL_FEED_TEST = "sim/test_feed_cell.py"
NERO_AUDIT = "validation/nero.py"
CELL_FEED = "sim/feed_cell.py"
NERO = "research/nero_probe.py"
BENCH = "research/bench173.py"
FACES = "research/faces173.py"
B7 = "research/b7_static.py"
STATIC_FK = {FACES, B7}
RS = "research/rs173.py"
RS_SCENE = "research/rs173_scene.py"
STOCK = {*STATIC_FK, RS, RS_SCENE, BENCH, NERO, "research/openarm_probe.py", "research/omy_probe.py"}
REPLAY = "telemetry/mixed_replay.py"
REPLAY_TEST = "telemetry/test_mixed_replay.py"
ENCLOSURE = "validation/enclosure.py"
ENCLOSURE_TEST = "validation/test_enclosure.py"
PAIR = "perception/drum_pair.py"
SINGLE = "perception/drum_unwrap.py"
SINGLE_TEST = "perception/test_drum_unwrap.py"
DRUM = "perception/drum_calibration.py"
DRUM_TEST = "perception/test_drum_calibration.py"
VIS = "perception/visibility.py"
VIS_TEST = "perception/test_visibility.py"
UNWRAP = "perception/unwrap.py"
UNWRAP_TEST = "perception/test_unwrap.py"
INSTANCES = "perception/instances.py"
INSTANCES_TEST = "perception/test_instances.py"
SENSOR = "perception/mixed_sensor.py"
SENSOR_TEST = "perception/test_mixed_sensor.py"
DELTA = "telemetry/contact_delta.py"
DELTA_TEST = "telemetry/test_contact_delta.py"
CODEC = "telemetry/mixed_codec.py"
CODEC_TEST = "telemetry/test_mixed_codec.py"
ROLES = [
    (FOREGROUND_TEST, "audit"),
    (FOREGROUND, "audit"),
    (SOFT_AUDIT_TEST, "audit"),
    (SOFT_AUDIT, "audit"),
    (HANDOVER_VERIFY_TEST, "audit"),
    (HANDOVER_VERIFY, "audit"),
    (SUPERVISOR_TEST, "audit"),
    (SESSION, "plant"),
    (SUPERVISOR, "audit"),
    (JOIN_SCORE, "audit"),
    (TAIL, "policy"),
    (TAIL_TEST, "policy"),
    (JOIN_PLAN, "policy"),
    (JOIN_RUN, "plant"),
    (JOIN_TEST, "audit"),
    (RACK_TEST, "plant"),
    (RACK, "plant"),
    (F01_CAPTURE, "audit"),
    (F01_SCORE, "audit"),
    (FEED_READ, "policy"),
    (FEED_READ_TEST, "policy"),
    (H03_SCORE, "audit"),
    (H03_PREDICT, "policy"),
    (H03_CAPTURE, "audit"),
    (TOP_TEST, "policy"),
    (TOP_READ, "policy"),
    (INLET_SCORE, "audit"),
    (INLET_RUN, "plant"),
    (INLET_TEST, "policy"),
    (INLET, "policy"),
    (BAG_NATIVE, "audit"),
    (BAG_NATIVE_TEST, "audit"),
    (BAG_PROBE, "audit"),
    (BAG_PROBE_TEST, "audit"),
    (SOFT_RUN_TEST, "audit"),
    (SOFT_SCORE, "audit"),
    (SOFT_RUN, "plant"),
    (TRANSFER_VERIFY_TEST, "audit"),
    (TRANSFER_VERIFY, "audit"),
    (HANDOVER_RUN_TEST, "plant"),
    (HANDOVER_RUN, "plant"),
    (SOFT_TEST, "plant"),
    (SOFT, "plant"),
    (INTERACTIVE_TEST, "audit"),
    (INTERACTIVE, "plant"),
    (REALTIME_TEST, "audit"),
    (REALTIME, "audit"),
    (TRANSFER_TEST, "plant"),
    (TRANSFER, "plant"),
    (RAIL_SCORE, "audit"),
    (HANDOVER_TEST, "plant"),
    (P03, "plant"),
    (HANDOVER, "plant"),
    (RAIL_TEST, "audit"),
    (RAIL, "plant"),
    (LAYERS_TEST, "policy"),
    (LAYERS, "policy"),
    (RECTIFY_SCORE, "audit"),
    (RECTIFY_TEST, "audit"),
    (RECTIFY, "policy"),
    (D01_SCORE, "audit"),
    (DRUM_BATCH_TEST, "audit"),
    (DRUM_BATCH, "plant"),
    (PICK_VERIFY_TEST, "audit"),
    (PICK_VERIFY, "audit"),
    (UNDER_SCORE, "audit"),
    (UNDER_SCAN, "policy"),
    (OPTICS_TEST, "audit"),
    (OPTICS, "audit"),
    (UNDER, "plant"),
    (STATION_TEST, "audit"),
    (CLIENT, "policy"),
    (STATION, "plant"),
    (PICK_AUDIT_TEST, "audit"),
    (PICK_AUDIT, "audit"),
    (J_GATE, "policy"),
    (J_GATE_TEST, "policy"),
    (PRINT_PLAN, "policy"),
    (PRINT_RUN, "plant"),
    (PRINT_CASE, "audit"),
    (PRINT_SCORE, "audit"),
    (DOCK, "policy"),
    (DOCK_RUN, "plant"),
    (DOCK_SCORE, "audit"),
    (DOCK_TEST, "audit"),
    (FACE_AUDIT, "audit"),
    (FACE_CASE, "audit"),
    (STATIC_QUERY, "audit"),
    (STATIC_CASE, "audit"),
    (H_ANALYSIS, "audit"),
    (H_ANALYSIS_TEST, "audit"),
    (H04, "plant"),
    (H04_CASE, "audit"),
    (PAIR_POLICY, "policy"),
    (PAIR_RUN, "plant"),
    (PAIR_SCORE, "audit"),
    (PAIR_CASE, "audit"),
    (J02, "policy"),
    (J02_TEST, "policy"),
    (OPERATOR, "plant"),
    (STREAM, "audit"),  # read-only state stream of a running station
    (STREAM_J02, "audit"),  # scripted public J02 fixtures on the stream
    (STREAM_MIX, "audit"),  # scripted mixed parcels on the stream, HUD reads the drawn item
    (STREAM_VIEW, "audit"),  # local viewer: writes qpos into its own never-stepped MjData
    (OPERATOR_TEST, "audit"),
    (J02_STATION, "plant"),
    (J02_STATION_TEST, "audit"),
    (V4, "audit"),
    (V4_TEST, "audit"),
    (H05, "policy"),
    (H05_CASE, "audit"),
    (WAIT_RUN, "plant"),
    (WAIT_CASE, "audit"),
    (H05_RUN, "plant"),
    (STRIP, "policy"),
    (STRIP_TEST, "audit"),
    (STRIP_BUILD, "audit"),
    (OBSERVE, "audit"),
    (OBS_CELL, "plant"),
    (OBS_TEST, "audit"),
    (STRIP_RUN, "plant"),
    (STRIP_SCORE, "audit"),
    (WAIT_MORE, "plant"),
    (WAIT_MORE_TEST, "audit"),
    (HINGE, "policy"),
    (HINGE_TEST, "audit"),
    (BLIND, "audit"),
    (BLIND_TEST, "audit"),
    (THREE, "audit"),
    (LANDING, "audit"),
    (LANDING_TEST, "audit"),
    (THREE_TEST, "audit"),
    (ISOLATED_RUN, "plant"),
    (ISOLATED_SCORE, "audit"),
    (ISOLATED_CASE, "audit"),
    (H06, "policy"),
    (H06_STATIC, "plant"),
    (H06_TEST, "audit"),
    (PRIVATE_FIXTURE, "plant"),
    (PRIVATE_CASE, "audit"),
    (H06_RUN, "plant"),
    (H06_PREFIX, "audit"),
    (P01, "policy"),
    (P01_CAPTURE, "plant"),
    (P01_SCORE, "audit"),
    (P01_TEST, "audit"),
    (CUSTODY, "audit"),
    (CUSTODY_TEST, "audit"),
    (DUAL_SUP, "audit"),
    (DUAL_CELL, "plant"),
    (DUAL_TEST, "audit"),
    (BRAKE, "policy"),
    (BRAKE_TEST, "audit"),
    (BRAKE_RUN, "plant"),
    (BRAKE_SCORE, "audit"),
    (BEADS, "policy"),
    (BEAD_TEST, "audit"),
    (H07, "policy"),
    (H07_CASE, "audit"),
    (COVERAGE, "policy"),
    (COVERAGE_TEST, "audit"),
    (ROUND_PLAN, "plant"),
    (ROUND_PLAN_TEST, "audit"),
    (H07_RUN, "plant"),
    (H07_RECORD_TEST, "audit"),
    (P02_READ, "audit"),
    (P02_MOUNT, "plant"),
    (P02_TEST, "audit"),
    (THREE_VERIFY, "audit"),
    (THREE_VERIFY_TEST, "audit"),
    (SLOPE, "policy"),
    (SLOPE_CASE, "audit"),
    (SLOPE_RUN, "plant"),
    (SLOPE_SCORE, "audit"),
    (SLOPE_TEST, "audit"),
    (HANDOFF, "audit"),
    (PANEL_RUN, "audit"),
    (HANDOFF_TEST, "audit"),
    (PANEL_RUN_TEST, "audit"),
    (COMPACT, "audit"),
    (COMPACT_TEST, "audit"),
    (ROUND_MOTION, "policy"),
    (ROUND_RUN, "plant"),
    (ROUND_MOTION_TEST, "audit"),
    (ROUND_AUDIT, "audit"),
    (OUTLINE, "policy"),
    (OFFSET_MOUNT, "plant"),
    (OUTLINE_TEST, "audit"),
    (ROLL_QUERY, "audit"),
    (ROLL_TEST, "audit"),
    (BINDING, "audit"),
    (BINDING_TEST, "audit"),
    (PARALLAX, "policy"),
    (PARALLAX_TEST, "audit"),
    (H08, "audit"),
    (H08_TEST, "audit"),
    (P03_READ, "policy"),
    (P03_CAPTURE, "plant"),
    (P03_SCORE, "audit"),
    (P03_TEST, "audit"),
    (IMPULSE, "plant"),
    (IMPULSE_TEST, "audit"),
    (H08_RUN, "plant"),
    (H08_RUN_TEST, "audit"),
    (FAN_RUN, "plant"),
    (FAN_SCORE, "audit"),
    (FAN_TEST, "audit"),
    (RECEIPT_LOG, "audit"),
    (RECEIPT_CASE, "audit"),
    (YAW_PLAN, "policy"),
    (YAW_CASE, "audit"),
    (YAW_DRIFT, "audit"),
    (ROLL_BRANCH, "audit"),
    (ROLL_BRANCH_TEST, "audit"),
    (BOUND_STATION, "plant"),
    (BOUND_CASE, "audit"),
    (P04_CAPTURE, "plant"),
    (P04_SCORE, "audit"),
    (P04_TEST, "audit"),
    (AXIAL, "policy"),
    (AXIAL_CASE, "audit"),
    (AXIAL_RUN, "plant"),
    (AXIAL_AUDIT, "audit"),
    (MJB_READ, "plant"),
    (MJB_CASE, "audit"),
    (MJB_PIPE, "audit"),
    (MJB_CHILD, "audit"),
    (MJB_PIPE_CASE, "audit"),
    (CAPSULE_PROBE, "plant"),
    (CAPSULE_CASE, "audit"),
    (SCRIPT_INTENT, "policy"),
    (SCRIPT_INTENT_CASE, "audit"),
    (SHUTTLE, "policy"),
    (SHUTTLE_TEST, "audit"),
    (MIX_VIEWS, "audit"),
    (MIX_TRIAL, "plant"),
    (MIX_FLOW, "policy"),
    (MIX_TEST, "audit"),
    (PANEL_VIEWS, "audit"),
    (PREVIEW, "policy"),
    (PREVIEW_TEST, "policy"),
    (LIVE_TEST, "policy"),
    (LIVE, "policy"),
    (PRINT_TEST, "audit"),
    (BOTTOM, "audit"),
    (OUTFEED_TEST, "plant"),
    (SCAN_SCORE, "audit"),
    (SCAN, "policy"),
    (SCAN_CAM, "plant"),
    (PAPER, "plant"),
    (OUTFEED, "plant"),
    (PICK_RUN, "plant"),
    (PICK_TEST, "policy"),
    (PICK, "policy"),
    (PB_TEST, "audit"),
    (PB_LIVE, "plant"),
    (PRESS_VERIFY_TEST, "audit"),
    (PRESS_VERIFY, "audit"),
    (ARRIVAL_SCORE, "audit"),
    (PANEL_TEST, "policy"),
    (SHOT, "plant"),
    (PICKS, "policy"),
    (SELECT, "policy"),
    (SELECT_TEST, "policy"),
    (PANEL, "policy"),
    (PRESS, "plant"),
    (PRESS_TEST, "plant"),
    (NERO_SCENE, "audit"),
    (FILM, "audit"),
    (REPLAY_FILM, "audit"),  # read: sealed J02 blind archives, landing grade and frame composition only
    (REPLAY_SCENE, "audit"),  # read: Blender replay of sealed blind-set traces, no physics
    (RAW, "audit"),
    (RAW_TEST, "audit"),
    (REINTEGRATE, "audit"),
    (REINTEGRATE_TEST, "audit"),
    (CAMERA, "plant"),
    (PREDICT, "policy"),
    (POSE, "policy"),
    (POSE_TEST, "policy"),
    (SCORE, "audit"),
    (SENSE, "policy"),
    (SENSE_TEST, "policy"),
    (ARRIVAL, "plant"),
    (PAIR, "audit"),
    (SINGLE, "policy"),
    (SINGLE_TEST, "policy"),
    (DRUM, "audit"),
    (DRUM_TEST, "audit"),
    (VIS, "audit"),
    (VIS_TEST, "audit"),
    (UNWRAP, "policy"),
    (UNWRAP_TEST, "policy"),
    (INSTANCES, "policy"),
    (INSTANCES_TEST, "policy"),
    (SENSOR, "audit"),
    (SENSOR_TEST, "audit"),
    (DELTA, "audit"),
    (DELTA_TEST, "audit"),
    (CODEC, "audit"),
    (CODEC_TEST, "audit"),
    (ARM, "plant"),
    (TRIAL, "plant"),
    (ARM_TEST, "plant"),
    (CLICK, "audit"),
    (CLICK_TEST, "audit"),
    (NERO_AUDIT_TEST, "audit"),
    (CELL_FEED_TEST, "policy"),
    (NERO_AUDIT, "audit"),
    (CELL_FEED, "plant"),
    (ENCLOSURE, "audit"),
    (ENCLOSURE_TEST, "audit"),
    (REPLAY, "audit"),
    (REPLAY_TEST, "audit"),
    *((path, "plant") for path in STOCK),  # isolated stock models only
    ("cockpit/protocol.py", "policy"),  # pinned: the browser-facing gateway never sees truth
    ("cockpit/server.py", "policy"),
    ("cockpit/picking.py", "policy"),  # calibrated depth, public gauge and pressure only
    ("cockpit/baseline.py", "policy"),  # scripted operator: same inputs as Skydive
    ("validation/__init__.py", "audit"),  # empty package for independent acceptance fixtures
    ("validation/mixed.py", "audit"),  # independent trace analysis only
    ("validation/test_mixed.py", "audit"),  # synthetic traces
    ("validation/reach.py", "audit"),  # private forward kinematics, no station commands
    ("validation/bench.py", "audit"),  # stand-alone instrumented mechanical fixtures
    ("validation/test_validation.py", "audit"),  # synthetic tolerances
    ("perception/optics.py", "audit"),  # offline optics measurements against rendered synthetic labels
    ("perception/station_projection.py", "audit"),  # offline face projections, not a camera input
    ("perception/test_projection.py", "audit"),
    ("evaluation/sealed.py", "audit"),  # isolated assessor, exclusive reservation before sampling
    ("evaluation/test_sealed.py", "audit"),  # synthetic receipts, ledger and pipe failures
    ("evaluation/line_audit.py", "audit"),  # streaming reductions over strictly verified line contacts
    ("evaluation/test_line_audit.py", "audit"),  # synthetic registration and order fixtures
    ("sim/line.py", "policy"),  # projected layout and occupancy latch
    ("sim/test_line.py", "policy"),
    ("perception/decoder.py", "policy"),
    ("perception/router.py", "policy"),
    ("perception/labels.py", "plant"),
    ("perception/scene.py", "plant"),
    ("perception/bench.py", "audit"),  # grader process: generates truth and scores reads
    ("perception/sweep.py", "audit"),
    ("perception/station_check.py", "audit"),  # grader: expected px and tilt from the station model
    ("perception/test_perception.py", "audit"),
    ("cockpit/station.py", "plant"),  # read: the one cockpit module that constructs and steps the Sim
    ("runner/test_batch.py", "audit"),  # schedule, private fault fixtures and gateway handoff checks
    ("runner/batch.py", "audit"),  # private registration, hashes and serial child processes
    ("runner/segment.py", "plant"),  # private station and fault injection, no operator
    ("evaluation/capture.py", "audit"),  # standalone witness, never receives station input
    ("evaluation/test_capture.py", "audit"),  # simulated window trees and images only
    ("evaluation/test_support_audit.py", "audit"),  # forged support and recovery array fixtures
    ("evaluation/support_audit.py", "audit"),  # frozen contact replay and independent support assessment
    ("evaluation/prepare.py", "audit"),  # private references, registration and per-segment fault inputs
    ("evaluation/dataset.py", "audit"),  # read: offline sample generator, writes grader-only truth
    ("evaluation/grade.py", "audit"),  # read: separate grading process over a finished batch
    ("evaluation/faults.py", "plant"),  # read: in-process fault hook, writes only sim.leak_extra and sim.supply
    ("evaluation/trial.py", "audit"),  # read: truth-driven oracle harness, registered oracle_truth, never scored
    ("evaluation/test_evaluation.py", "audit"),  # read: grading rules on fixtures, no simulation
    ("evaluation/test_integration.py", "audit"),  # read: runs cockpit run_batch, then grades it against truth
    ("cockpit/test_station.py", "audit"),  # read: runs the real bridge and checks it against truth
    ("render/feed_scene.py", "audit"),  # recorded geometry only
    ("render/feed.py", "audit"),  # numeric reconstruction only
    ("render/test_feed.py", "audit"),  # synthetic arrays, no Blender
    ("render/test_render.py", "audit"),  # synthetic bundle tampering and interpolation tests
    ("render/bundle.py", "audit"),  # read: verifies a recorded package into a bundle; no MuJoCo, no sim/
    ("render/scene.py", "audit"),  # read: offline Blender re-render from the bundle only
    ("render/calib.py", "audit"),  # read: checks Blender against the bundle and MuJoCo reference frames
    ("render/mjref.py", "audit"),  # read: reference frames from a recorded checkpoint, kinematics only
    ("sim/skills.py", "skill"),  # plant-side, but skill point picking reads no truth (0001 B1)
    ("sim/test_support.py", "skill"),  # tests consume Bearing directly, no truth exemption needed
    ("sim/support.py", "skill"),  # instrumented fork drive: sensor input, no parcel or fault state
    ("sim/interlocks.py", "policy"),  # pure sensor latches
    ("sim/test_interlocks.py", "policy"),  # synthetic pressure and encoder traces
    ("sim/check_contacts.py", "plant"),
    ("sim/check_label_faces.py", "plant"),
    ("sim/check_reach.py", "plant"),
    ("sim/experiments.py", "plant"),
    ("sim/parcel_mix.py", "plant"),  # varied parcel generator and scripted physical validation, reads truth to grade
    ("sim/fetch_assets.py", "plant"),
    ("sim/ik.py", "plant"),
    ("sim/test_mixed_feed.py", "policy"),  # experiment fixtures only
    ("sim/mixed_feed.py", "plant"),  # standalone measurements, no station or policy imports
    ("sim/platform_probe.py", "plant"),
    ("sim/runtime.py", "plant"),
    ("sim/scene.py", "plant"),
    ("sim/sweep.py", "plant"),
    ("sim/test_static.py", "plant"),
    ("telemetry/", "audit"),
    ("scripts/", "audit"),
    ("research/", "audit"),
]
# Root MVP: discrete simulation without a physics engine. Any other root-level file is policy.
ROOT_MVP = {"benchmark.py", "demo.py", "expected.py", "probe.py", "qwen_policy.py", "station.py", "vision.py"}
ROOT_MVP |= {"test_benchmark.py", "test_station.py"}
POLICY_THIRD_PARTY = {"numpy", "zxingcpp", "PIL"}  # pixels in, codes out; no simulator handle
SIM_ENV = ("sim", "perception", "telemetry", "cockpit", "evaluation", "runner", "validation")  # all run with sim/.venv
# Exact-path environments inside render/: Blender's bundled Python, and one MuJoCo reference renderer.
BLENDER = {"bpy", "mathutils", "bpy_extras", "numpy"}
FILE_ENVS = {f"render/{n}": ("blender", BLENDER) for n in ("bundle.py", "scene.py", "calib.py", "test_render.py")}
FILE_ENVS["render/mjref.py"] = ("sim", {"mujoco", "numpy", "PIL", "zxingcpp"})
MESH = "render/feed.py"
MESH_TEST = "render/test_feed.py"
MESH_SCENE = "render/feed_scene.py"
MESH_IMPORTS = {MESH: set(), MESH_TEST: {MESH}, MESH_SCENE: {MESH, "render/scene.py"}}
FILE_ENVS[MESH_SCENE] = ("blender", {"bpy", "numpy", "mathutils"})
FILE_ENVS[MESH] = FILE_ENVS[MESH_TEST] = ("blender", {"numpy"})
FILE_ENVS[FILM] = ("sim", {"numpy", "PIL"})
MESH_IMPORTS.update({FILM: {RAW}, RAW: set(), RAW_TEST: {RAW}})
FILE_ENVS[RAW] = FILE_ENVS[RAW_TEST] = FILE_ENVS[MESH]
MESH_IMPORTS[NERO_SCENE] = {RAW, MESH, MESH_SCENE, "render/scene.py"}
FILE_ENVS[NERO_SCENE] = FILE_ENVS[MESH_SCENE]
MESH_IMPORTS[REPLAY_SCENE] = {RAW, MESH, NERO_SCENE, "render/scene.py"}
FILE_ENVS[REPLAY_SCENE] = ("blender", {"bpy", "numpy"})
FILE_ENVS[REPLAY_FILM] = ("sim", {"numpy", "PIL", "zxingcpp"})
FEED = "sim/mixed_feed.py"
FEED_TEST = "sim/test_mixed_feed.py"
MIXED = "validation/mixed.py"
MIXED_TEST = "validation/test_mixed.py"
INSTANCE_LIBS = {
    PAIR: {"csv", "hashlib", "json", "pathlib", "sys", "numpy", "PIL", "perception"},
    SINGLE: {"json", "pathlib", "numpy", "perception"},
    SINGLE_TEST: {"unittest", "numpy", "perception"},
    DRUM: {"csv", "hashlib", "json", "pathlib", "numpy", "PIL", "perception"},
    DRUM_TEST: {"unittest", "numpy", "perception"},
    VIS: {"csv", "hashlib", "json", "pathlib", "numpy", "PIL", "perception"},
    VIS_TEST: {"unittest", "numpy", "perception"},
    SENSOR: {"csv", "hashlib", "io", "json", "pathlib", "sys", "xml", "itertools", "numpy", "PIL", "perception"},
    SENSOR_TEST: {"numpy", "unittest", "perception"},
    UNWRAP_TEST: {"unittest", "numpy", "perception"},
    UNWRAP: {"json", "numpy", "perception"},
    INSTANCES: {"numpy", "pathlib", "json", "perception"},
    INSTANCES_TEST: {"unittest", "numpy", "perception"},
}
CODEC_LIBS = {
    CODEC: {"argparse", "hashlib", "json", "math", "resource", "tempfile", "time", "zlib", "pathlib", "numpy"},
    CODEC_TEST: {"json", "tempfile", "unittest", "pathlib", "numpy", "mixed_codec", "telemetry"},
}
DELTA_LIBS = {
    DELTA: {"argparse", "hashlib", "json", "resource", "tempfile", "time", "zlib", "pathlib", "numpy", "mujoco"},
    DELTA_TEST: {"unittest", "tempfile", "json", "pathlib", "numpy", "contact_delta"},
}
ARM_LIBS = {
    CAPSULE_PROBE: {"hashlib", "json", "io", "time", "pathlib", "xml", "shutil", "mujoco", "numpy", "sim"},
    MJB_PIPE: {
        "hashlib",
        "os",
        "subprocess",
        "sys",
        "pathlib",
        "numpy",
        "mujoco",
        "three_binding",
        "perception",
        "sim",
    },
    MJB_READ: {"hashlib", "mujoco"},
    AXIAL_RUN: {"json", "pathlib", "numpy", "perception", "sim"},
    P04_CAPTURE: {"hashlib", "json", "time", "pathlib", "mujoco", "numpy", "perception", "sim"},
    ROLL_BRANCH: {"xml", "mujoco", "numpy", "sim"},
    FAN_RUN: {"hashlib", "io", "json", "pathlib", "mujoco", "numpy", "sim"},
    H08_RUN: {"sys", "pathlib", "json", "numpy", "mujoco", "sim"},
    IMPULSE: {"hashlib", "json", "io", "time", "pathlib", "xml", "shutil", "mujoco", "numpy", "sim"},
    P03_CAPTURE: {"hashlib", "json", "time", "pathlib", "mujoco", "numpy", "perception", "sim"},
    ROLL_QUERY: {"numpy", "mujoco", "xml", "sim"},
    OFFSET_MOUNT: {"numpy", "perception", "sim"},
    ROUND_RUN: {"json", "pathlib", "xml", "numpy", "perception", "sim"},
    SLOPE_RUN: {"hashlib", "io", "json", "pathlib", "mujoco", "numpy", "sim"},
    THREE_VERIFY: {"hashlib", "io", "json", "math", "pathlib", "numpy", "mujoco", "zxingcpp"},
    P02_MOUNT: {"math", "numpy", "mujoco", "sim", "perception"},
    H07_RUN: {"numpy", "mujoco", "io", "json", "pathlib", "sys", "sim"},
    ROUND_PLAN: {"pathlib", "numpy", "mujoco", "sim"},
    BRAKE_RUN: {"hashlib", "io", "json", "pathlib", "numpy", "sim"},
    P01_CAPTURE: {"hashlib", "json", "pathlib", "time", "numpy", "perception", "sim"},
    H06_RUN: {"numpy", "mujoco", "sim", "io", "json", "pathlib", "hashlib"},
    PRIVATE_FIXTURE: {"hashlib", "json", "math", "re", "xml", "mujoco", "numpy", "zxingcpp", "perception", "sim"},
    H06_STATIC: {"numpy", "mujoco", "sim"},
    ISOLATED_RUN: {"numpy", "mujoco", "pathlib", "io", "json", "xml", "hashlib", "sim"},
    WAIT_MORE: {"json", "time", "pathlib", "numpy", "sim"},
    STRIP_RUN: {"json", "io", "pathlib", "hashlib", "numpy", "mujoco", "sim"},
    STRIP_BUILD: {"numpy", "mujoco", "sim"},
    H05_RUN: {"numpy", "mujoco", "json", "io", "hashlib", "pathlib", "sim"},
    WAIT_RUN: {"json", "time", "pathlib", "numpy", "sim"},
    OPERATOR: {"time", "json", "pathlib", "io", "numpy", "cockpit", "sim"},
    STREAM_J02: {"json", "sys", "tempfile", "time", "pathlib", "mujoco", "sim"},
    PAIR_RUN: {"numpy", "mujoco", "pathlib", "io", "json", "xml", "hashlib", "sim"},
    H04_CASE: {"unittest", "numpy", "sim"},
    H04: {"hashlib", "io", "json", "pathlib", "mujoco", "numpy", "sim"},
    STATIC_QUERY: {"numpy", "mujoco", "sim"},
    DOCK_RUN: {"json", "math", "sys", "pathlib", "mujoco", "numpy", "sim"},
    PRINT_CASE: {"unittest", "numpy", "sim"},
    PRINT_RUN: {"json", "pathlib", "time", "xml", "mujoco", "numpy", "sim", "perception"},
    HANDOVER_VERIFY: {"argparse", "hashlib", "json", "numpy", "mujoco", "nero_replay", "transfer_replay"},
    MIX_TRIAL: {"numpy", "json", "mujoco", "pathlib", "sim", "perception"},
    MIX_FLOW: {"numpy", "sim"},
    MIX_TEST: {"numpy", "sim", "unittest"},
    JOIN_RUN: {"json", "pathlib", "time", "xml", "mujoco", "numpy", "sim"},
    JOIN_TEST: {"unittest", "numpy", "sim"},
    RACK_TEST: {"unittest", "numpy", "sim"},
    RACK: {"json", "sys", "pathlib", "numpy", "mujoco", "sim"},
    F01_CAPTURE: {"hashlib", "json", "pathlib", "time", "numpy", "mujoco", "sim", "perception"},
    H03_CAPTURE: {"hashlib", "json", "pathlib", "numpy", "mujoco", "sim", "perception"},
    INLET_RUN: {"json", "pathlib", "sys", "shutil", "xml", "numpy", "mujoco", "sim"},
    BAG_NATIVE: {"io", "json", "numpy", "mujoco", "sim"},
    BAG_NATIVE_TEST: {"unittest", "numpy", "sim"},
    SOFT_RUN: {"hashlib", "json", "pathlib", "shutil", "time", "zipfile", "xml", "numpy", "mujoco", "sim"},
    TRANSFER_VERIFY: {"argparse", "hashlib", "json", "numpy", "mujoco", "nero_replay"},
    HANDOVER_RUN: {"hashlib", "io", "json", "pathlib", "mujoco", "numpy", "sim"},
    SOFT: {"numpy", "xml", "sim"},
    REALTIME: {"hashlib", "io", "json", "numpy", "PIL", "mujoco", "nero_replay", "pick_replay"},
    TRANSFER: {"hashlib", "io", "json", "pathlib", "sys", "numpy", "mujoco", "sim"},
    P03: {"io", "json", "pathlib", "numpy", "mujoco", "sim"},
    HANDOVER: {"math", "mujoco", "numpy", "sim"},
    PICK_VERIFY: {"argparse", "hashlib", "io", "math", "json", "numpy", "mujoco", "nero_replay", "press_replay"},
    UNDER: {"hashlib", "json", "pathlib", "mujoco", "numpy", "PIL", "perception", "sim"},
    STATION: {
        "sim",
        "perception",
        "cockpit",
        "numpy",
        "argparse",
        "hashlib",
        "io",
        "json",
        "os",
        "pathlib",
        "queue",
        "subprocess",
        "sys",
        "threading",
        "time",
    },
    SCAN_CAM: {"hashlib", "json", "pathlib", "xml", "numpy", "mujoco", "PIL", "perception", "sim"},
    PAPER: {"hashlib", "io", "pathlib", "xml", "PIL", "numpy", "mujoco", "perception"},
    OUTFEED: {"numpy", "mujoco", "sim"},
    PICK_RUN: {"io", "json", "pathlib", "numpy", "mujoco", "sim"},
    PB_LIVE: {"hashlib", "io", "json", "os", "sys", "time", "pathlib", "xml", "numpy", "mujoco"},
    PRESS_VERIFY: {"argparse", "json", "numpy", "mujoco", "nero_replay"},
    SHOT: {"hashlib", "json", "pathlib", "numpy", "sim"},
    PRESS: {"hashlib", "json", "math", "sys", "pathlib", "mujoco", "numpy", "sim"},
    PRESS_TEST: {"mujoco", "numpy", "unittest", "sim"},
    REINTEGRATE: {"argparse", "hashlib", "math", "json", "pathlib", "numpy", "mujoco"},
    CAMERA: {"copy", "hashlib", "math", "xml", "json", "pathlib", "numpy", "mujoco", "sim"},
    ARRIVAL: {"hashlib", "io", "json", "sys", "pathlib", "numpy", "mujoco", "sim"},
    ARM: {"hashlib", "math", "pathlib", "xml", "numpy", "mujoco"},
    TRIAL: {"hashlib", "json", "sys", "pathlib", "numpy", "mujoco", "sim"},
    ARM_TEST: {"shutil", "tempfile", "unittest", "pathlib", "numpy", "mujoco", "sim"},
}
CELL_LIBS = {
    PREVIEW_TEST: {"unittest", "runner"},
    PREVIEW: {"base64", "hashlib", "io", "json", "os", "re", "stat", "struct", "zipfile", "zlib", "http", "pathlib"},
    SHUTTLE_TEST: {"math", "dataclasses", "unittest", "sim"},
    SHUTTLE: {"math", "dataclasses"},
    SCRIPT_INTENT_CASE: {"unittest", "numpy", "cockpit"},
    SCRIPT_INTENT: {"hashlib", "math", "re", "numpy"},
    CAPSULE_CASE: {"unittest", "numpy", "sim"},
    MJB_PIPE_CASE: {"unittest", "three_pipe"},
    MJB_CHILD: {"hashlib", "os", "sys", "pathlib", "runner"},
    MJB_CASE: {"hashlib", "io", "unittest", "runner"},
    AXIAL_AUDIT: {"hashlib", "json", "pathlib", "numpy"},
    AXIAL_CASE: {"unittest", "numpy", "sim"},
    AXIAL: {"numpy", "sim"},
    P04_TEST: {"unittest", "numpy", "perception"},
    P04_SCORE: {"hashlib", "json", "pathlib", "numpy", "perception"},
    BOUND_CASE: {"unittest", "numpy", "runner"},
    BOUND_STATION: {"json", "time", "os", "stat", "pathlib", "numpy", "cockpit", "runner", "sim"},
    ROLL_BRANCH_TEST: {"unittest", "numpy", "sim"},
    YAW_DRIFT: {"json", "numpy", "sim"},
    YAW_CASE: {"numpy", "unittest", "sim"},
    YAW_PLAN: {"numpy", "sim"},
    RECEIPT_CASE: {"unittest", "tempfile", "pathlib", "os", "threading", "three_witness"},
    RECEIPT_LOG: {"fcntl", "hashlib", "json", "os", "pathlib", "stat", "threading", "time"},
    FAN_TEST: {"numpy", "unittest", "sim"},
    FAN_SCORE: {"json", "numpy", "pathlib", "sim"},
    H08_RUN_TEST: {"unittest", "numpy", "sim"},
    IMPULSE_TEST: {"unittest", "numpy", "sim"},
    P03_TEST: {"unittest", "numpy", "perception"},
    P03_SCORE: {"hashlib", "json", "pathlib", "numpy", "perception"},
    P03_READ: {"numpy", "perception"},
    H08_TEST: {"numpy", "unittest", "sim"},
    H08: {"numpy"},
    PARALLAX_TEST: {"numpy", "unittest", "sim"},
    PARALLAX: {"numpy", "math"},
    BINDING_TEST: {"unittest", "numpy", "three_binding"},
    BINDING: {"hashlib", "json", "pathlib", "numpy", "three_replay"},
    ROLL_TEST: {"numpy", "unittest", "sim"},
    OUTLINE_TEST: {"unittest", "numpy", "perception"},
    OUTLINE: {"math", "numpy", "perception"},
    ROUND_AUDIT: {"hashlib", "json", "pathlib", "numpy"},
    ROUND_MOTION_TEST: {"unittest", "numpy", "sim"},
    ROUND_MOTION: {"numpy", "sim"},
    HANDOFF: {"ast", "os", "secrets", "signal", "stat", "subprocess", "sys", "pathlib", "runner"},
    PANEL_RUN: {"ast", "os", "secrets", "signal", "stat", "subprocess", "sys", "pathlib", "runner"},
    HANDOFF_TEST: {"unittest", "runner"},
    PANEL_RUN_TEST: {"unittest", "runner"},
    COMPACT_TEST: {"unittest", "runner"},
    COMPACT: {"ast", "os", "secrets", "signal", "stat", "sys", "pathlib", "runner"},
    SLOPE_TEST: {"unittest", "numpy", "sim"},
    SLOPE_SCORE: {"hashlib", "json", "pathlib", "numpy"},
    SLOPE_CASE: {"math", "unittest", "numpy", "sim"},
    SLOPE: {"math", "numpy", "sim"},
    THREE_VERIFY_TEST: {"unittest", "numpy", "three_replay"},
    P02_TEST: {"unittest", "numpy", "perception"},
    P02_READ: {"hashlib", "json", "pathlib", "numpy", "perception"},
    H07_RECORD_TEST: {"unittest", "numpy", "sim"},
    ROUND_PLAN_TEST: {"unittest", "numpy", "sim"},
    COVERAGE_TEST: {"unittest", "numpy", "perception"},
    COVERAGE: {"math", "numpy"},
    H07_CASE: {"unittest", "numpy", "sim"},
    H07: {"numpy", "sim"},
    BEAD_TEST: {"numpy", "unittest", "sim"},
    BEADS: {"numpy"},
    BRAKE_SCORE: {"numpy", "json", "hashlib", "pathlib", "sim"},
    BRAKE_TEST: {"numpy", "unittest", "sim"},
    BRAKE: {"math"},
    DUAL_TEST: {"unittest", "runner"},
    DUAL_CELL: {"json", "os", "sys", "threading", "pathlib", "cockpit", "runner"},
    DUAL_SUP: {"ast", "json", "os", "secrets", "signal", "stat", "subprocess", "sys", "time", "pathlib", "runner"},
    CUSTODY_TEST: {"sys", "tempfile", "unittest", "pathlib", "nero_custody"},
    CUSTODY: {"fcntl", "os", "stat", "json", "pathlib", "evaluation", "nero_blind", "nero_three"},
    P01_TEST: {"numpy", "unittest", "perception"},
    P01_SCORE: {"numpy", "hashlib", "json", "pathlib"},
    P01: {"numpy", "math", "perception"},
    H06_PREFIX: {"numpy", "unittest", "sim"},
    PRIVATE_CASE: {"numpy", "unittest", "perception"},
    H06_TEST: {"unittest", "numpy", "sim"},
    H06: {"numpy"},
    ISOLATED_CASE: {"unittest", "pathlib"},
    ISOLATED_SCORE: {"numpy", "json", "hashlib", "pathlib"},
    THREE_TEST: {"json", "sys", "unittest", "pathlib", "nero_blind", "nero_three"},
    THREE: {"json", "re", "nero_blind", "evaluation"},
    LANDING: {"glob", "json", "os", "sys", "numpy"},
    LANDING_TEST: {"json", "subprocess", "sys", "tempfile", "unittest", "pathlib", "numpy"},
    BLIND_TEST: {"json", "sys", "unittest", "pathlib", "nero_blind"},
    BLIND: {"hashlib", "json", "re"},
    HINGE_TEST: {"unittest", "numpy", "sim"},
    HINGE: {"numpy"},
    WAIT_MORE_TEST: {"unittest", "sim"},
    STRIP_SCORE: {"json", "hashlib", "numpy", "pathlib", "sim"},
    OBS_TEST: {"unittest", "runner"},
    OBS_CELL: {"argparse", "io", "json", "os", "sys", "pathlib", "numpy", "runner"},
    OBSERVE: {"ast", "json", "os", "secrets", "signal", "stat", "subprocess", "sys", "pathlib", "runner"},
    STRIP_TEST: {"numpy", "unittest", "sim"},
    STRIP: {"numpy"},
    WAIT_CASE: {"numpy", "unittest", "sim"},
    H05_CASE: {"unittest", "numpy", "sim"},
    H05: {"numpy", "sim"},
    V4_TEST: {"unittest", "runner"},
    V4: {"ast", "sys", "pathlib", "runner"},
    J02_STATION_TEST: {"unittest", "runner"},
    J02_STATION: {"threading", "time", "json", "cockpit", "sim"},
    OPERATOR_TEST: {"unittest", "numpy", "sim", "cockpit"},
    J02_TEST: {"unittest", "cockpit"},
    J02: {"json", "http", "cockpit"},
    PAIR_CASE: {"numpy", "unittest", "sim"},
    PAIR_SCORE: {"numpy", "json", "hashlib", "pathlib"},
    PAIR_POLICY: {"numpy", "sim"},
    H_ANALYSIS_TEST: {"numpy", "unittest", "sim"},
    H_ANALYSIS: {"numpy", "json", "pathlib", "sim"},
    STATIC_CASE: {"numpy", "unittest", "sim"},
    FACE_CASE: {"numpy", "unittest", "sim"},
    FACE_AUDIT: {"numpy", "pathlib", "hashlib"},
    DOCK_TEST: {"unittest", "numpy", "sim"},
    DOCK_SCORE: {"json", "pathlib", "hashlib", "numpy"},
    DOCK: {"math", "numpy", "sim"},
    PRINT_SCORE: {"json", "pathlib", "numpy", "sim"},
    PRINT_PLAN: {"hashlib", "time", "perception", "sim"},
    J_GATE_TEST: {"json", "unittest", "cockpit"},
    J_GATE: {"hashlib", "json", "math", "re", "secrets", "threading", "time", "http", "cockpit"},
    FOREGROUND_TEST: {"runner", "unittest"},
    FOREGROUND: {
        "runner",
        "argparse",
        "ast",
        "json",
        "os",
        "pathlib",
        "secrets",
        "signal",
        "stat",
        "subprocess",
        "sys",
    },
    SOFT_AUDIT_TEST: {"unittest", "numpy", "validation"},
    SOFT_AUDIT: {"hashlib", "json", "pathlib", "numpy", "validation", "xml"},
    HANDOVER_VERIFY_TEST: {"unittest", "numpy", "handover_replay"},
    SUPERVISOR_TEST: {"unittest", "runner"},
    SESSION: {"argparse", "io", "json", "os", "sys", "pathlib", "numpy", "runner"},
    SUPERVISOR: {
        "argparse",
        "ast",
        "hashlib",
        "json",
        "os",
        "pathlib",
        "secrets",
        "signal",
        "subprocess",
        "sys",
        "time",
    },
    F01_SCORE: {"hashlib", "json", "pathlib", "numpy"},
    FEED_READ: {"math", "numpy", "perception"},
    FEED_READ_TEST: {"unittest", "numpy", "perception"},
    H03_SCORE: {"hashlib", "json", "pathlib", "numpy"},
    H03_PREDICT: {"hashlib", "json", "pathlib", "numpy", "perception"},
    TOP_TEST: {"numpy", "unittest", "perception"},
    TOP_READ: {"math", "numpy", "perception"},
    INLET_SCORE: {"json", "pathlib", "hashlib", "numpy", "xml"},
    INLET_TEST: {"unittest", "numpy", "sim"},
    INLET: {"numpy"},
    BAG_PROBE: {"json", "numpy", "sim"},
    BAG_PROBE_TEST: {"unittest", "numpy", "sim"},
    SOFT_RUN_TEST: {"unittest", "numpy", "sim"},
    SOFT_SCORE: {"numpy", "json", "hashlib", "pathlib", "sim"},
    TRANSFER_VERIFY_TEST: {"unittest", "numpy", "transfer_replay"},
    HANDOVER_RUN_TEST: {"unittest", "numpy", "sim"},
    SOFT_TEST: {"numpy", "unittest", "sim"},
    INTERACTIVE_TEST: {"runner", "unittest", "threading", "json", "http", "re"},
    INTERACTIVE: {
        "runner",
        "cockpit",
        "argparse",
        "io",
        "json",
        "os",
        "queue",
        "sys",
        "threading",
        "time",
        "pathlib",
        "numpy",
    },
    REALTIME_TEST: {"unittest", "numpy", "realtime_replay"},
    TRANSFER_TEST: {"unittest", "numpy", "sim"},
    RAIL_SCORE: {"json", "pathlib", "numpy", "sim"},
    HANDOVER_TEST: {"unittest", "numpy", "sim"},
    RAIL_TEST: {"unittest", "xml", "numpy", "sim"},
    RAIL: {"json", "pathlib", "shutil", "sys", "xml", "sim"},
    LAYERS_TEST: {"numpy", "unittest", "sim"},
    LAYERS: {"numpy"},
    RECTIFY_SCORE: {"hashlib", "json", "pathlib", "PIL", "numpy"},
    RECTIFY_TEST: {"numpy", "unittest", "perception"},
    RECTIFY: {"hashlib", "io", "json", "pathlib", "numpy", "PIL", "perception"},
    D01_SCORE: {"json", "pathlib", "hashlib", "numpy"},
    DRUM_BATCH_TEST: {"unittest", "numpy", "sim"},
    DRUM_BATCH: {"json", "pathlib", "shutil", "sys", "numpy", "sim"},
    PICK_VERIFY_TEST: {"numpy", "unittest", "pick_replay"},
    UNDER_SCORE: {"hashlib", "json", "pathlib"},
    UNDER_SCAN: {"hashlib", "io", "json", "pathlib", "numpy", "PIL", "perception"},
    OPTICS_TEST: {"numpy", "unittest", "perception"},
    OPTICS: {"numpy"},
    STATION_TEST: {"runner", "cockpit", "math", "threading", "unittest", "numpy"},
    CLIENT: {"PIL", "numpy", "http", "hashlib", "io", "json", "re", "secrets", "sys", "time"},
    PICK_AUDIT_TEST: {"validation", "unittest", "numpy"},
    PICK_AUDIT: {"validation", "json", "pathlib", "numpy", "zxingcpp"},
    LIVE_TEST: {"unittest", "cockpit", "numpy", "math", "hashlib", "secrets", "http", "threading", "json"},
    LIVE: {"cockpit", "math", "json", "hashlib", "time", "numpy"},
    PRINT_TEST: {"unittest", "numpy", "perception"},
    BOTTOM: {"hashlib", "json", "pathlib", "numpy"},
    OUTFEED_TEST: {"sim", "unittest"},
    SCAN_SCORE: {"hashlib", "json", "pathlib"},
    SCAN: {"hashlib", "io", "json", "pathlib", "numpy", "PIL", "perception"},
    PICK_TEST: {"sim", "unittest", "numpy", "perception"},
    JOIN_SCORE: {"numpy", "json", "pathlib", "sim"},
    TAIL: {"math"},
    TAIL_TEST: {"sim", "unittest"},
    JOIN_PLAN: {"numpy", "perception", "sim"},
    PICK: {"math", "numpy", "sim", "perception"},
    PB_TEST: {"sim", "unittest", "numpy", "xml"},
    PRESS_VERIFY_TEST: {"unittest", "numpy", "press_replay"},
    ARRIVAL_SCORE: {"hashlib", "json", "pathlib", "math", "numpy"},
    PANEL_TEST: {"hashlib", "http", "json", "math", "secrets", "threading", "unittest", "numpy", "cockpit"},
    PICKS: {"hashlib", "json", "pathlib", "perception"},
    SELECT: {"numpy", "perception"},
    SELECT_TEST: {"unittest", "numpy", "perception"},
    PANEL: {
        "argparse",
        "hashlib",
        "io",
        "json",
        "math",
        "secrets",
        "threading",
        "time",
        "http",
        "pathlib",
        "numpy",
        "PIL",
    },
    REINTEGRATE_TEST: {"hashlib", "json", "unittest", "numpy", "nero_replay"},
    POSE: {"math", "numpy"},
    POSE_TEST: {"math", "unittest", "numpy", "perception"},
    PREDICT: {"pathlib", "hashlib", "json", "numpy", "perception"},
    SCORE: {"pathlib", "hashlib", "json", "math"},
    SENSE: {"numpy"},
    SENSE_TEST: {"unittest", "numpy", "sim"},
    CLICK: {"hashlib", "json", "re"},
    CLICK_TEST: {"json", "sys", "unittest", "pathlib", "click_audit"},
    NERO_AUDIT_TEST: {"unittest", "validation", "numpy", "xml"},
    CELL_FEED_TEST: {"math", "unittest", "xml", "sim"},
    NERO_AUDIT: {"argparse", "hashlib", "json", "pathlib", "xml", "numpy"},
    CELL_FEED: {"math", "random", "xml", "sim"},
}
OFFLINE_IMPORTS = {
    MIX_VIEWS: {MIX_TRIAL, PANEL_VIEWS},
    MIX_TRIAL: {MIX_FLOW, FEED_READ, PAPER, INLET_RUN, ARRIVAL, RACK, JOIN_PLAN, JOIN_RUN, PRINT_PLAN, TRANSFER},
    MIX_FLOW: {INLET, PRESS, JOIN_PLAN},
    MIX_TEST: {MIX_FLOW},
    PANEL_VIEWS: {PRINT_RUN},
    PREVIEW_TEST: {PREVIEW},
    PREVIEW: set(),
    SHUTTLE_TEST: {SHUTTLE},
    SHUTTLE: set(),
    SCRIPT_INTENT_CASE: {SCRIPT_INTENT},
    SCRIPT_INTENT: set(),
    CAPSULE_CASE: {CAPSULE_PROBE},
    CAPSULE_PROBE: {ROLL_QUERY, IMPULSE},
    MJB_PIPE_CASE: {MJB_PIPE},
    MJB_CHILD: {BOUND_STATION, MJB_READ},
    MJB_PIPE: {BINDING, PAPER, PRESS, PRINT_RUN},
    MJB_CASE: {MJB_READ},
    MJB_READ: set(),
    AXIAL_AUDIT: set(),
    AXIAL_RUN: {CELL_FEED, SENSE, ARRIVAL, ARM, ROUND_MOTION, AXIAL, ROUND_RUN, TRANSFER, "perception/decoder.py"},
    AXIAL_CASE: {AXIAL},
    AXIAL: {ROUND_MOTION, YAW_PLAN},
    P04_TEST: {P04_CAPTURE, P04_SCORE},
    P04_SCORE: {P01_SCORE, P03_SCORE},
    P04_CAPTURE: {
        P03_CAPTURE,
        P03_READ,
        P01_CAPTURE,
        OFFSET_MOUNT,
        PRIVATE_FIXTURE,
        INLET,
        INLET_RUN,
        ARRIVAL,
        RACK,
        JOIN_PLAN,
        JOIN_RUN,
        TRIAL,
    },
    BOUND_CASE: {BOUND_STATION},
    BOUND_STATION: {J02, DUAL_CELL, J02_STATION, OPERATOR},
    ROLL_BRANCH_TEST: {ROLL_BRANCH},
    ROLL_BRANCH: {ROLL_QUERY},
    YAW_DRIFT: {ROUND_AUDIT, ROUND_MOTION, YAW_PLAN},
    YAW_CASE: {YAW_PLAN},
    YAW_PLAN: {ROUND_PLAN, PRESS},
    RECEIPT_CASE: {RECEIPT_LOG},
    RECEIPT_LOG: set(),
    FAN_TEST: {FAN_SCORE},
    FAN_SCORE: {PARALLAX, SLOPE_SCORE},
    FAN_RUN: {DOCK, DOCK_RUN, PARALLAX, SLOPE, SLOPE_RUN, TAIL, ARRIVAL, RACK, JOIN_PLAN, JOIN_RUN, TRANSFER},
    H08_RUN_TEST: {H08_RUN},
    H08_RUN: {H07_RUN, H06_STATIC, H08, TRIAL},
    IMPULSE_TEST: {IMPULSE},
    IMPULSE: {ROLL_QUERY},
    P03_TEST: {P03_READ, P03_CAPTURE, P03_SCORE},
    P03_SCORE: {P01_SCORE},
    P03_CAPTURE: {
        P03_READ,
        P01_CAPTURE,
        OFFSET_MOUNT,
        PRIVATE_FIXTURE,
        INLET,
        INLET_RUN,
        ARRIVAL,
        RACK,
        JOIN_PLAN,
        JOIN_RUN,
        TRIAL,
    },
    P03_READ: {OUTLINE, FEED_READ, "perception/decoder.py"},
    H08_TEST: {H08},
    H08: set(),
    PARALLAX_TEST: {PARALLAX},
    PARALLAX: set(),
    BINDING_TEST: {BINDING},
    BINDING: {THREE_VERIFY},
    ROLL_TEST: {ROLL_QUERY},
    ROLL_QUERY: {ARM},
    OUTLINE_TEST: {OUTLINE, OFFSET_MOUNT},
    OFFSET_MOUNT: {P02_MOUNT, COVERAGE, RACK, TRIAL},
    OUTLINE: {POSE, COVERAGE},
    ROUND_AUDIT: set(),
    ROUND_MOTION_TEST: {ROUND_MOTION},
    ROUND_RUN: {CELL_FEED, SENSE, ARRIVAL, ARM, ROUND_MOTION, TRANSFER, "perception/decoder.py"},
    ROUND_MOTION: {ROUND_PLAN, PRESS, JOIN_PLAN},
    HANDOFF: {COMPACT, DUAL_SUP, SUPERVISOR},
    PANEL_RUN: {HANDOFF, COMPACT, DUAL_SUP, SUPERVISOR},
    HANDOFF_TEST: {HANDOFF, FOREGROUND_TEST},
    PANEL_RUN_TEST: {PANEL_RUN, FOREGROUND_TEST},
    COMPACT_TEST: {COMPACT},
    COMPACT: {DUAL_SUP, SUPERVISOR},
    SLOPE_TEST: {SLOPE_SCORE},
    SLOPE_SCORE: set(),
    SLOPE_RUN: {DOCK, DOCK_RUN, SLOPE, TAIL, ARRIVAL, RACK, JOIN_PLAN, JOIN_RUN, TRANSFER},
    SLOPE_CASE: {SLOPE},
    SLOPE: {DOCK, PAIR_POLICY, TAIL},
    THREE_VERIFY_TEST: {THREE_VERIFY},
    THREE_VERIFY: set(),
    P02_TEST: {P02_MOUNT, P02_READ},
    P02_MOUNT: {RACK, TRIAL, COVERAGE},
    P02_READ: {COVERAGE, FEED_READ, "perception/decoder.py"},
    H07_RECORD_TEST: {H07_RUN},
    H07_RUN: {H06_STATIC, H06_RUN, H07, TRIAL},
    ROUND_PLAN_TEST: {ROUND_PLAN},
    ROUND_PLAN: {SENSE, OUTFEED, PRESS},
    COVERAGE_TEST: {COVERAGE},
    COVERAGE: set(),
    H07_CASE: {H07},
    H07: {H06},
    BEAD_TEST: {BEADS},
    BEADS: set(),
    BRAKE_SCORE: {BRAKE, ISOLATED_SCORE},
    BRAKE_RUN: {BRAKE, ISOLATED_RUN},
    BRAKE_TEST: {BRAKE},
    BRAKE: set(),
    DUAL_TEST: {DUAL_CELL, DUAL_SUP, FOREGROUND_TEST},
    DUAL_CELL: {J02, J02_STATION},
    DUAL_SUP: {FOREGROUND, SUPERVISOR},
    CUSTODY_TEST: {CUSTODY},
    CUSTODY: {BLIND, THREE},
    P01_TEST: {P01, P01_SCORE},
    P01_SCORE: set(),
    P01_CAPTURE: {PRIVATE_FIXTURE, FEED_READ, P01, INLET, INLET_RUN, ARRIVAL, JOIN_PLAN, JOIN_RUN},
    P01: {FEED_READ, "perception/decoder.py"},
    H06_PREFIX: {H06_RUN},
    H06_RUN: {H06_STATIC, TRIAL},
    PRIVATE_CASE: {PRIVATE_FIXTURE},
    PRIVATE_FIXTURE: {FEED_READ, RACK, TRANSFER, TRIAL, "perception/labels.py"},
    H06_TEST: {H06, H06_STATIC},
    H06_STATIC: {ARM, H05, H06, PRESS},
    H06: set(),
    ISOLATED_CASE: set(),
    ISOLATED_SCORE: set(),
    ISOLATED_RUN: {PAIR_POLICY, DOCK_RUN, DOCK, TAIL, ARRIVAL, INLET_RUN, INLET, RACK, JOIN_PLAN, JOIN_RUN, TRANSFER},
    THREE_TEST: {BLIND, THREE},
    THREE: {BLIND},
    LANDING: set(),
    LANDING_TEST: set(),
    BLIND_TEST: {BLIND},
    BLIND: set(),
    HINGE_TEST: {HINGE},
    HINGE: set(),
    WAIT_MORE_TEST: {WAIT_MORE},
    WAIT_MORE: {
        OPERATOR,
        PRINT_RUN,
        PRINT_PLAN,
        RACK,
        JOIN_PLAN,
        JOIN_RUN,
        TRANSFER,
        ARRIVAL,
        INLET,
        INLET_RUN,
        WAIT_RUN,
    },
    STRIP_SCORE: {STRIP},
    STRIP_RUN: {STRIP_BUILD, STRIP, ARRIVAL, JOIN_RUN, JOIN_PLAN},
    OBS_TEST: {OBSERVE, OBS_CELL, FOREGROUND_TEST},
    OBS_CELL: {SESSION, INTERACTIVE},
    OBSERVE: {V4, FOREGROUND, SUPERVISOR},
    STRIP_BUILD: {DOCK, DOCK_RUN, TAIL, RACK, STRIP},
    STRIP_TEST: {STRIP},
    STRIP: set(),
    H05_RUN: {ARM, TRIAL, H05},
    WAIT_CASE: {WAIT_RUN},
    WAIT_RUN: {OPERATOR, PRINT_RUN, PRINT_PLAN, RACK, JOIN_PLAN, JOIN_RUN, TRANSFER, ARRIVAL, INLET, INLET_RUN},
    H05_CASE: {H05},
    H05: {H04},
    V4_TEST: {V4},
    V4: {FOREGROUND, SUPERVISOR},
    J02_STATION_TEST: {J02_STATION},
    J02_STATION: {J02, OPERATOR},
    OPERATOR_TEST: {OPERATOR, J02},
    STREAM_J02: {STREAM, PRINT_RUN, JOIN_RUN},
    OPERATOR: {J02, INLET, INLET_RUN, ARRIVAL, RACK, JOIN_PLAN, JOIN_RUN, PRINT_PLAN, PRINT_RUN, TRANSFER},
    J02_TEST: {J02, J_GATE_TEST},
    J02: {J_GATE},
    PAIR_CASE: {PAIR_POLICY},
    PAIR_SCORE: set(),
    PAIR_RUN: {PAIR_POLICY, DOCK_RUN, DOCK, TAIL, ARRIVAL, INLET_RUN, INLET, RACK, JOIN_PLAN, JOIN_RUN, TRANSFER},
    PAIR_POLICY: {TAIL, DOCK, INLET},
    H04_CASE: {H04},
    H04: {ARM, TRIAL, PRESS, OUTFEED, HANDOVER, HANDOVER_RUN},
    H_ANALYSIS_TEST: {H_ANALYSIS},
    H_ANALYSIS: {HANDOVER_RUN, OUTFEED, PRESS, TRIAL},
    STATIC_CASE: {STATIC_QUERY},
    STATIC_QUERY: {FACE_AUDIT},
    FACE_CASE: {FACE_AUDIT},
    FACE_AUDIT: set(),
    DOCK_TEST: {DOCK},
    DOCK_SCORE: set(),
    DOCK_RUN: {DOCK, TAIL, ARRIVAL, RACK, JOIN_PLAN, JOIN_RUN, TRANSFER},
    DOCK: {TAIL},
    PRINT_SCORE: {TRANSFER},
    PRINT_CASE: {PRINT_PLAN, PRINT_RUN},
    PRINT_RUN: {INLET, INLET_RUN, ARRIVAL, ARM, RACK, JOIN_PLAN, JOIN_RUN, TRANSFER, PAPER, FEED_READ, PRINT_PLAN},
    PRINT_PLAN: {JOIN_PLAN, FEED_READ, TOP_READ},
    J_GATE_TEST: {J_GATE},
    J_GATE: {PANEL},
    FOREGROUND_TEST: {FOREGROUND, SUPERVISOR_TEST},
    FOREGROUND: {SUPERVISOR},
    SOFT_AUDIT_TEST: {SOFT_AUDIT},
    SOFT_AUDIT: {ENCLOSURE, NERO_AUDIT},
    HANDOVER_VERIFY_TEST: {HANDOVER_VERIFY},
    HANDOVER_VERIFY: {REINTEGRATE, TRANSFER_VERIFY},
    SUPERVISOR_TEST: {SUPERVISOR},
    SESSION: {INTERACTIVE},
    SUPERVISOR: set(),
    JOIN_SCORE: {TRANSFER},
    TAIL: set(),
    TAIL_TEST: {TAIL},
    JOIN_PLAN: {FEED_READ, TOP_READ, PRESS},
    JOIN_RUN: {INLET, INLET_RUN, ARRIVAL, ARM, RACK, JOIN_PLAN, TRANSFER},
    JOIN_TEST: {RACK, JOIN_PLAN, JOIN_RUN},
    RACK_TEST: {RACK},
    RACK: {ARM, TRANSFER},
    F01_CAPTURE: {FEED_READ, PAPER, ARM, TRANSFER, INLET, INLET_RUN, ARRIVAL},
    F01_SCORE: set(),
    FEED_READ: {TOP_READ, "perception/decoder.py"},
    FEED_READ_TEST: {FEED_READ},
    H03_SCORE: set(),
    H03_PREDICT: {TOP_READ},
    H03_CAPTURE: {ARM, PAPER},
    TOP_TEST: {TOP_READ},
    TOP_READ: {POSE, "perception/decoder.py"},
    INLET_SCORE: set(),
    INLET_RUN: {CELL_FEED, INLET, ARRIVAL, ARM, TRANSFER},
    INLET_TEST: {INLET},
    INLET: set(),
    BAG_NATIVE: {ARM, SOFT_RUN, PB_LIVE},
    BAG_NATIVE_TEST: {BAG_NATIVE},
    BAG_PROBE: {SOFT, SOFT_SCORE, PRESS, OUTFEED, PB_LIVE},
    BAG_PROBE_TEST: {BAG_PROBE},
    SOFT_RUN_TEST: {SOFT_RUN, SOFT_SCORE},
    SOFT_SCORE: {PB_LIVE},
    SOFT_RUN: {ARM, SOFT, PRESS, TRIAL, CELL_FEED},
    TRANSFER_VERIFY_TEST: {TRANSFER_VERIFY},
    TRANSFER_VERIFY: {REINTEGRATE},
    HANDOVER_RUN_TEST: {HANDOVER_RUN},
    HANDOVER_RUN: {ARM, PRESS, OUTFEED, TRIAL, HANDOVER},
    SOFT_TEST: {SOFT},
    SOFT: {ARM, PRESS, OUTFEED, CELL_FEED},
    INTERACTIVE_TEST: {INTERACTIVE, STATION_TEST},
    INTERACTIVE: {PANEL, STATION},
    REALTIME_TEST: {REALTIME},
    REALTIME: {REINTEGRATE, PICK_VERIFY},
    TRANSFER_TEST: {TRANSFER},
    TRANSFER: {ARM, OUTFEED, PRESS, TRIAL},
    RAIL_SCORE: {D01_SCORE},
    HANDOVER_TEST: {HANDOVER},
    P03: {SENSE, ARRIVAL, ARM, PICK, LAYERS, TRIAL},
    HANDOVER: {ARM, PRESS},
    RAIL_TEST: {RAIL, RAIL_SCORE},
    RAIL: {ARRIVAL},
    LAYERS_TEST: {LAYERS},
    LAYERS: set(),
    RECTIFY_SCORE: set(),
    RECTIFY_TEST: {RECTIFY},
    RECTIFY: {"perception/decoder.py"},
    D01_SCORE: set(),
    DRUM_BATCH_TEST: {DRUM_BATCH, D01_SCORE},
    DRUM_BATCH: {CELL_FEED, ARRIVAL},
    PICK_VERIFY_TEST: {PICK_VERIFY},
    PICK_VERIFY: {PRESS_VERIFY, REINTEGRATE},
    UNDER_SCORE: set(),
    UNDER_SCAN: {"perception/decoder.py"},
    OPTICS_TEST: {OPTICS},
    OPTICS: set(),
    UNDER: {ARM, PAPER, OPTICS},
    STATION_TEST: {CLIENT, STATION, LIVE, PANEL},
    CLIENT: set(),
    STATION: {ARM, PICK, SENSE, ARRIVAL, LIVE, PANEL, POSE, SELECT},
    PICK_AUDIT_TEST: {PICK_AUDIT},
    PICK_AUDIT: {NERO_AUDIT},
    LIVE_TEST: {LIVE, PANEL},
    LIVE: {PANEL},
    PRINT_TEST: {BOTTOM, PAPER},
    BOTTOM: set(),
    OUTFEED_TEST: {OUTFEED},
    SCAN_SCORE: set(),
    SCAN: {"perception/decoder.py"},
    SCAN_CAM: {ARM, PAPER},
    PAPER: {"perception/labels.py"},
    OUTFEED: {ARM, PICK, PRESS},
    PICK_RUN: {TRIAL, ARM, PICK, ARRIVAL, SENSE, CELL_FEED},
    PICK_TEST: {PICK, POSE},
    PICK: {ARM, PRESS, SELECT},
    PB_TEST: {PB_LIVE},
    PB_LIVE: set(),
    PRESS_VERIFY_TEST: {PRESS_VERIFY},
    PRESS_VERIFY: {REINTEGRATE},
    ARRIVAL_SCORE: set(),
    PANEL_TEST: {PANEL},
    SHOT: {ARM, ARRIVAL, SENSE},
    PICKS: {PREDICT, SELECT},
    SELECT: {POSE},
    SELECT_TEST: {SELECT, POSE},
    PANEL: set(),
    PRESS: {ARM, TRIAL},
    PRESS_TEST: {ARM, PRESS},
    REINTEGRATE: set(),
    REINTEGRATE_TEST: {REINTEGRATE},
    CAMERA: {ARM, CELL_FEED},
    PREDICT: {POSE},
    POSE: set(),
    POSE_TEST: {POSE},
    SCORE: set(),
    SENSE: set(),
    SENSE_TEST: {SENSE},
    ARRIVAL: {ARM, CELL_FEED, SENSE},
    ARM: set(),
    TRIAL: {ARM},
    ARM_TEST: {ARM, TRIAL},
    CLICK: set(),
    CLICK_TEST: {CLICK},
    NERO_AUDIT_TEST: {NERO_AUDIT},
    CELL_FEED_TEST: {CELL_FEED},
    NERO_AUDIT: set(),
    CELL_FEED: {FEED},
    PAIR: {DRUM, SENSOR},
    SINGLE: {UNWRAP, "perception/decoder.py"},
    SINGLE_TEST: {SINGLE},
    DELTA: set(),
    DELTA_TEST: {DELTA},
    DRUM: {VIS, SENSOR},
    DRUM_TEST: {DRUM},
    VIS: {SENSOR},
    VIS_TEST: {VIS},
    UNWRAP_TEST: {UNWRAP},
    UNWRAP: {INSTANCES, "perception/decoder.py"},
    INSTANCES: {"perception/decoder.py"},
    INSTANCES_TEST: {INSTANCES},
    SENSOR: {"perception/decoder.py", "perception/labels.py"},
    SENSOR_TEST: {SENSOR},
    CODEC: set(),
    CODEC_TEST: {CODEC},
    ENCLOSURE: set(),
    ENCLOSURE_TEST: {ENCLOSURE},
}
SIM_LIMITS = {
    **{path: {"numpy"} for path in OFFLINE_IMPORTS},
    PREVIEW: set(),
    PREVIEW_TEST: set(),
    MIX_TRIAL: {"mujoco", "numpy"},
    MIX_VIEWS: {"mujoco", "numpy", "PIL"},
    PANEL_VIEWS: {"numpy", "mujoco", "PIL"},
    PICK_AUDIT: {"numpy", "zxingcpp"},
    CLICK: set(),
    CLICK_TEST: set(),
    CELL_FEED: set(),
    CELL_FEED_TEST: set(),
    PAIR: {"numpy", "PIL"},
    PANEL: {"numpy", "PIL"},
    CLIENT: {"numpy", "PIL"},
    DRUM: {"numpy", "PIL"},
    VIS: {"numpy", "PIL"},
    SENSOR: {"numpy", "PIL"},
    **{path: {"mujoco", "numpy"} for path in STOCK | ARM_LIBS.keys()},
    THREE_VERIFY: {"numpy", "mujoco", "zxingcpp"},
    P01_CAPTURE: {"numpy"},
    B7: {"mujoco", "numpy", "scipy"},
    PRIVATE_FIXTURE: {"numpy", "mujoco", "zxingcpp"},
    PRIVATE_CASE: {"numpy"},
    PAPER: {"numpy", "mujoco", "PIL"},
    SCAN_CAM: {"numpy", "mujoco", "PIL"},
    SCAN: {"numpy", "PIL"},
    UNDER_SCAN: {"numpy", "PIL"},
    RECTIFY: {"numpy", "PIL"},
    RECTIFY_SCORE: {"numpy", "PIL"},
    UNDER: {"numpy", "mujoco", "PIL"},
    REALTIME: {"numpy", "mujoco", "PIL"},
    FEED: {"mujoco", "numpy"},
    FEED_TEST: set(),
    DELTA: {"numpy", "mujoco"},
    REPLAY: {"numpy", "mujoco"},
    REPLAY_TEST: {"numpy"},
    MIXED: {"numpy"},
    MIXED_TEST: {"numpy"},
}
ISOLATED = ("evaluation/", "render/", "runner/", "validation/")  # never feed private data back to the operator
PACKAGES = {*SIM_ENV, "render", "scripts", "research"}
IMPORT_NAME = {"zxing-cpp": "zxingcpp", "pillow": "PIL", "mlx-vlm": "mlx_vlm"}
PRAGMA = re.compile(r"#\s*policy:(.*)")
PRAGMA_FULL = re.compile(r"\s*allow\s+(B1|B2|B4)\s+(init|private|audit)\s+--\s+\S.*")
B2_WORD = re.compile("weld", re.I)  # policy: allow B2 audit -- the checker's own search pattern
THROUGHPUT = re.compile(
    r"throughput|takt|tact|cycle_?time|(items?|parcels?|units?|picks?)_?per_?(hour|h|min|s)|\b[up]p[hm]\b|节拍|吞吐|件/(小)?时",
    re.I,
)
COUNTS = re.compile(r"success|passed|correct|delivered|quarantined|misdeliver", re.I)
LAG_S = 0.5  # 0001 section 8: an instantaneous lag beyond this invalidates the batch


def role(path):
    path = posixpath.normpath(path.replace("\\", "/"))  # "sim/../cockpit/x.py" must not borrow sim/'s role
    if path in ROOT_MVP:
        return "plant"
    return next(
        (r for prefix, r in ROLES if path == prefix or path.startswith(prefix) and prefix.endswith("/")), "policy"
    )


def _requirements(path, seen=()):
    names = set()
    for line in (ROOT / path).read_text(encoding="utf-8").splitlines():
        line = line.split("#")[0].strip()
        if line.startswith("-r"):
            names |= _requirements(line[2:].strip(), seen)
        elif line:
            names.add(re.split(r"[=<>!~\[; ]", line)[0])
    return names


def _declared(names):
    return {IMPORT_NAME.get(n.lower(), n.lower().replace("-", "_")) for n in names}


def env_of(path):
    if path in FILE_ENVS:
        return FILE_ENVS[path]
    top = path.split("/")[0] if "/" in path else ""
    if top in SIM_ENV or path in SIM_LIMITS:
        deps = tomllib.loads((ROOT / "sim/pyproject.toml").read_text(encoding="utf-8"))["project"]["dependencies"]
        declared = _declared(re.split(r"[=<>!~\[; ]", d)[0] for d in deps)
        if path == B7:
            # Direct probe-only declaration must match the existing simulation lock.
            req = ROOT / "research/b7-requirements.txt"
            lock = ROOT / "sim/uv.lock"
            if req.resolve() == req and req.is_file() and lock.resolve() == lock and lock.is_file():
                packages = tomllib.loads(lock.read_text())["package"]
                versions = [pkg["version"] for pkg in packages if pkg["name"] == "scipy"]
                if versions == ["1.18.1"] and req.read_text().strip() == "scipy==1.18.1":
                    declared.add("scipy")
        return "sim", declared & SIM_LIMITS[path] if path in SIM_LIMITS else declared
    if top in ("scripts", "research"):
        return "tools", set()  # python3 -I, stdlib only
    if top == "":
        return "root", _declared(_requirements("requirements.txt") | _requirements("requirements-mlx.txt"))
    return "unknown:" + top, set()


def _docstrings(tree):
    out = set()
    for n in ast.walk(tree):
        body = getattr(n, "body", None)
        if (
            isinstance(body, list)
            and body
            and isinstance(body[0], ast.Expr)
            and isinstance(body[0].value, ast.Constant)
        ):
            out.add(id(body[0].value))
    return out


def _attr(node):
    return node.attr if isinstance(node, ast.Attribute) else None


def _write_base(node, aliases):
    """Name of the WRITES or MODEL_WRITES field a target lands in, through subscripts and one-step local aliases."""
    while isinstance(node, (ast.Subscript, ast.Starred)):
        node = node.value
    if _attr(node) in WRITES | MODEL_WRITES:
        return node.attr
    if _attr(node) == "time":  # shortcut: only d.time / data.time / x.data.time, the usual MjData names
        base = node.value
        if isinstance(base, ast.Name) and base.id in ("d", "data") or _attr(base) == "data":
            return "time"
    if isinstance(node, ast.Name) and node.id in aliases:
        return aliases[node.id]
    return None


class Visitor(ast.NodeVisitor):
    def __init__(self, path, tree):
        self.path, self.role, self.hits, self.funcs, self.docs = path, role(path), [], [], _docstrings(tree)
        self.rigid_ids = {
            id(attr)
            for fn in tree.body
            if path == STRIP_BUILD and isinstance(fn, ast.FunctionDef) and fn.name == "compare"
            for stmt in fn.body
            if isinstance(stmt, ast.Return)
            and ast.unparse(stmt) == f"return (list(map(int, ids)), isolated.body_{B2_WORD.pattern}id[ids].tolist())"
            for attr in ast.walk(stmt)
            if isinstance(attr, ast.Attribute)
            and isinstance(attr.ctx, ast.Load)
            and attr.attr == f"body_{B2_WORD.pattern}id"
        }
        self.aliases = [{}]
        self.env, self.deps = env_of(path)
        self.dir = Path(path).parent
        # Exact physical inventory for rebuilding the model, not an operator observation.
        inventory = (
            "[{'face': lab.face, 'size': list(lab.size), 'offset': list(lab.offset), "
            "'png_sha256': sha256_file(lab.png)} for lab in p.labels]"
        )
        self.inventory_labels = {
            id(g.generators[0].iter)
            for fn in tree.body
            if path == "cockpit/station.py" and isinstance(fn, ast.FunctionDef) and fn.name == "_parcel_spec"
            for g in ast.walk(fn)
            if isinstance(g, ast.ListComp) and ast.unparse(g) == inventory
        }
        self.initial_leak = (
            {
                id(v)
                for kw in ast.walk(tree)
                if isinstance(kw, ast.keyword) and kw.arg == "sim_kwargs" and isinstance(kw.value, ast.Dict)
                for key, v in zip(kw.value.keys, kw.value.values, strict=True)
                if isinstance(key, ast.Constant) and key.value == "leak_extra" and ast.unparse(v) == "sim.leak_extra"
            }
            if path == "cockpit/station.py"
            else set()
        )

    def hit(self, node, rule, msg):
        self.hits.append((node.lineno, rule, msg, self.funcs[-1] if self.funcs else None))

    def visit_FunctionDef(self, node):
        self.funcs.append(node.name)
        self.aliases.append({})
        # Pre-scan bindings so an alias is known wherever it is used in this scope.
        for n in ast.walk(node):
            if isinstance(n, ast.Assign) and isinstance(n.value, (ast.Attribute, ast.Subscript)):
                base = _write_base(n.value, {})
                for t in n.targets:
                    if base and isinstance(t, ast.Name):
                        self.aliases[-1][t.id] = base
        self.generic_visit(node)
        self.aliases.pop()
        self.funcs.pop()

    visit_AsyncFunctionDef = visit_FunctionDef

    def visit_Module(self, node):
        for n in node.body:
            if isinstance(n, ast.Assign) and isinstance(n.value, (ast.Attribute, ast.Subscript)):
                base = _write_base(n.value, {})
                for t in n.targets:
                    if base and isinstance(t, ast.Name):
                        self.aliases[0][t.id] = base
        self.generic_visit(node)

    def _aliases(self):
        merged = {}
        for scope in self.aliases:
            merged.update(scope)
        return merged

    def _targets(self, node, targets):
        aliases = self._aliases()
        for t in targets:
            for e in t.elts if isinstance(t, (ast.Tuple, ast.List)) else [t]:
                base = None if isinstance(e, ast.Name) else _write_base(e, aliases)  # rebinding a name writes nothing
                if base:
                    self.write(node, base)
        self.generic_visit(node)

    def write(self, node, field, how="write to"):
        if field in MODEL_WRITES:
            self.hit(node, "B4", f"{how} model {field} at run time")
        else:
            self.hit(node, "B2", f"{how} {field}")

    def _search_path(self, node, value):
        for a in ast.walk(value):
            if isinstance(a, ast.Constant) and isinstance(a.value, str):
                top = a.value.replace("\\", "/").strip("/").split("/")[-1]
                if "research" in a.value:
                    self.hit(node, "D1", "sys.path points into research/")
                elif top in PACKAGES and self._foreign(top + "/"):
                    self.hit(node, "D2", f"sys.path points into {top}/, outside the {self.env} environment")

    def visit_Assign(self, node):
        if (
            self.path == FEED
            and self.funcs == ["switch_ccd"]
            and ast.unparse(node) in {"m.opt.ccd_tolerance = 1e-10", "m.opt.ccd_iterations = 140"}
        ):
            # Only the two literal assignments, with their surrounding guards checked below.
            return self.generic_visit(node)
        for target in node.targets:
            base = target.value if isinstance(target, ast.Subscript) else target
            if ast.unparse(base) == "sys.path":
                self._search_path(node, node.value)
        self._targets(node, node.targets)

    def visit_AugAssign(self, node):
        aliased = isinstance(node.target, ast.Name) and node.target.id in self._aliases()
        if aliased:
            self.write(node, self._aliases()[node.target.id])
            self.generic_visit(node)
        else:
            self._targets(node, [node.target])

    def visit_AnnAssign(self, node):
        self._targets(node, [node.target])

    def _decision(self):
        return self.role in ("policy", "skill") or (
            self.path == "cockpit/station.py" and self.funcs[:1] != ["load_input"]
        )

    def _private_key(self, node, key):
        if self._decision() and isinstance(key, ast.Constant) and key.value in PRIVATE_FIELDS | TRUTH | {"fault"}:
            self.hit(node, "B1", f"reads private field {key.value}")

    def visit_Subscript(self, node):
        if isinstance(node.ctx, ast.Load):
            self._private_key(node, node.slice)
        self.generic_visit(node)

    def visit_Call(self, node):
        if _attr(node.func) in ("get", "pop", "__getitem__") and node.args:
            self._private_key(node, node.args[0])
        f = node.func
        name = f.attr if isinstance(f, ast.Attribute) else f.id if isinstance(f, ast.Name) else None
        if self.path in (SIM_LIMITS.keys() | MESH_IMPORTS.keys()) and name == "load" and ast.unparse(f) != "json.load":
            if (
                self.path == REPLAY_SCENE
                and self.funcs == ["paper"]
                and ast.unparse(node) == "bpy.data.images.load(str(file))"
            ):
                return self.generic_visit(node)  # the print was hash-checked against the trial's registration
            if self.path == NERO_SCENE and ast.unparse(f) == "bpy.data.images.load":
                if (
                    self.funcs != ["printed_paper"]
                    or ast.unparse(node) != "bpy.data.images.load(str(nr.paper_file(index)))"
                ):
                    self.hit(node, "D2", "only the two original pinned prints are available")
                return self.generic_visit(node)
            if (
                self.path == THREE_VERIFY
                and self.funcs == ["project", "read"]
                and ast.unparse(node) == "load(folder, pins, name)"
            ):
                return self.generic_visit(node)
            if (
                self.path == BINDING
                and self.funcs == ["complete"]
                and ast.unparse(node) == "replay.load(folder, pins, name)"
            ):
                return self.generic_visit(node)
            if self.path == CUSTODY and (tuple(self.funcs), ast.unparse(node)) in {
                (("__enter__",), "load(fd)"),
                (("_append",), "load(self.fd)"),
                (("checkpoint",), "load(self.fd)"),
            }:
                return self.generic_visit(node)
            if self.path == MESH_SCENE and ast.unparse(node) == (
                "bpy.data.fonts.load(str(Path(bpy.utils.system_resource('DATAFILES', path='fonts'))"
                " / 'Noto Sans CJK Regular.woff2'))"
            ):
                return self.generic_visit(node)
            if not any(kw.arg == "allow_pickle" and ast.unparse(kw.value) == "False" for kw in node.keywords):
                self.hit(node, "D2", "experiment archives must explicitly disable pickle")
        if self.path in DELTA_LIBS:
            if name in {
                "eval",
                "exec",
                "__import__",
                "import_module",
                "DataSource",
                "loadtxt",
                "genfromtxt",
                "fromfile",
                "popen",
                "system",
            }:
                self.hit(node, "D2", "no external sources or execution in contact archive")
            if name in {"mj_step", "mj_forward", "MjData", "from_xml_string"} and (
                self.path != DELTA or self.funcs != ["predictions"]
            ):
                self.hit(node, "D2", "only the offline contact predictor can initialize or step")
            if self.path == DELTA:
                if name in {
                    "write_bytes",
                    "write_text",
                    "save",
                    "savez",
                    "savez_compressed",
                    "unlink",
                    "tofile",
                } and self.funcs != ["encode"]:
                    self.hit(node, "D2", "only encode may write the experimental archive")
                if name == "open" and ast.unparse(node) != "path.open('rb')":
                    self.hit(node, "D2", "contact archive opens only local read-only files")
                if name == "predict" and ast.unparse(node) != "predict(xml, a['speed'], a['stroke'])":
                    self.hit(node, "B2", "contact prediction takes only XML and two commands")
                if self.funcs == ["decode"] and name in {"source_data", "bench", "encode"}:
                    self.hit(node, "D2", "restore from archive alone")
        if self.path in CODEC_LIBS:
            if name in {
                "eval",
                "exec",
                "compile",
                "__import__",
                "import_module",
                "DataSource",
                "loadtxt",
                "genfromtxt",
                "fromfile",
                "open",
                "system",
                "popen",
                "mj_step",
                "mj_forward",
            }:
                self.hit(node, "D2", "no external execution, runtime or network sources in the codec")
            if name == "load" and not (self.path == CODEC and self.funcs == ["bench"]):
                self.hit(node, "D2", "the decoder must not read an original recording")
            if self.path == CODEC and name in {"write_bytes", "write_text", "save", "savez", "unlink", "tofile"}:
                if self.funcs != ["pack"] or name != "write_bytes":
                    self.hit(node, "D2", "only the encoder may write new archive files")
            if (
                self.path == CODEC
                and name == "read_bytes"
                and ast.unparse(node) not in {"index.read_bytes()", "f.read_bytes()"}
            ):
                self.hit(node, "D2", "reconstruction reads only the index and its shards")
        if self.path in MESH_IMPORTS and name in {
            "mj_step",
            "mj_forward",
            "mj_resetData",
            "mj_setState",
            "open",
            "unlink",
            "rename",
            "replace",
            "save",
            "savez",
            "savez_compressed",
            "tofile",
            "truncate",
            "exec",
            "eval",
            "system",
            "popen",
            "write_text",
            "write_bytes",
            "touch",
            "rmdir",
            "reset",
            "reset_state",
        }:
            if not (
                self.path == FILM
                and self.funcs == ["batch_frames"]
                and ast.unparse(node) == "Image.open(io.BytesIO(raw))"
                or self.path in {MESH_SCENE, NERO_SCENE, REPLAY_SCENE}
                and self.funcs == ["main"]
                and ast.unparse(node) == "(out / 'index.json').open('x', encoding='utf-8')"
            ):
                self.hit(node, "B2", "offline mesh reconstruction must not modify recordings or start physics")
        if (
            self.path in MESH_IMPORTS
            and ast.unparse(f).startswith("bpy.ops.")
            and ast.unparse(node)
            not in {
                "bpy.ops.wm.read_factory_settings(use_empty=True)",
                "bpy.ops.render.render(write_still=True)",
            }
        ):
            self.hit(node, "B2", "unexpected Blender operator")
        if (
            self.path in MESH_IMPORTS
            and name == "mkdir"
            and not (
                self.path == MESH and self.funcs == ["output"] and ast.unparse(node) == "folder.mkdir(exist_ok=False)"
            )
        ):
            self.hit(node, "B2", "only a new output directory is permitted")
        aliases = self._aliases()
        live = node.args and (isinstance(node.args[0], ast.Name) and node.args[0].id in ("d", "data"))
        live = live or node.args and _attr(node.args[0]) == "data"
        # shortcut: a copy is judged by its destination's name; copies into dst/d2/self.d count as private
        if self.path in {REPLAY, REPLAY_TEST} and name in {
            "save",
            "savez",
            "savez_compressed",
            "write_text",
            "write_bytes",
            "unlink",
            "rename",
        }:
            self.hit(node, "B2", "verification may not rewrite a recording")
        if self.path == REPLAY and name == "open" and ast.unparse(node) != "path.open('rb')":
            self.hit(node, "B2", "verification requires read-only files")
        if name in STATE_SETTERS and (name != "mj_copyData" or live or self.path in SIM_LIMITS):
            self.hit(node, "B2", f"{name} overwrites the simulation state")
        first = _write_base(node.args[0], aliases) if node.args else None
        if (name == "copyto" or name and name.startswith("mju_")) and first:
            self.write(node, first, f"{name} into")
        if name in ARG_WRITERS:
            for field in filter(None, (_write_base(a, aliases) for a in node.args)):
                self.write(node, field, f"{name} into")
        for kw in node.keywords:
            if kw.arg == "out" and (field := _write_base(kw.value, aliases)):
                self.write(node, field, f"{name}(out=) into")
        if name in INPLACE and isinstance(f, ast.Attribute) and _write_base(f.value, aliases):
            self.write(node, _write_base(f.value, aliases), f".{name}() on")
        if name in ("setattr", "getattr", "attrgetter", "hasattr"):
            for a in node.args:
                if isinstance(a, ast.Constant) and isinstance(a.value, str):
                    if name == "setattr" and a.value in WRITES | MODEL_WRITES:
                        self.write(node, a.value, "setattr")
                    elif name == "setattr" and self._decision() and a.value in PRIVATE_FIELDS:
                        self.hit(node, "B1", f"changes private field {a.value}")
                    elif name != "setattr" and self._decision() and a.value in TRUTH | PRIVATE_FIELDS | {"fault"}:
                        self.hit(node, "B1", f"{name} {a.value}")
        if name in ("insert", "append", "extend") and isinstance(f, ast.Attribute) and _attr(f.value) == "path":
            self._search_path(node, node)
        if name in ("import_module", "__import__"):
            arg = node.args[0] if node.args else None
            if isinstance(arg, ast.Constant) and isinstance(arg.value, str):
                self._module(node, arg.value)
            else:
                self.hit(node, "D2", f"{name} with a computed name cannot be checked")
        self.generic_visit(node)

    def visit_Attribute(self, node):
        # Only the initial configuration recorded by the station, never a decision input.
        if self._decision() and isinstance(node.ctx, (ast.Store, ast.Del)) and node.attr in {"supply", "leak_extra"}:
            if not (
                self.path == "cockpit/station.py"
                and self.funcs == ["_reset_at_boundary"]
                and isinstance(node.ctx, ast.Store)
                and ast.unparse(node) == "sim.supply"
            ):
                self.hit(node, "B1", f"changes injected pneumatic state {node.attr}")
        if self.funcs == ["_parcel_spec"] and id(node) in self.inventory_labels:
            return
        if self.funcs == ["__init__"] and id(node) in self.initial_leak:
            return
        if (
            self._decision()
            and isinstance(node.ctx, ast.Load)
            and (
                node.attr in TRUTH | PRIVATE_FIELDS
                or node.attr == "fault"
                and not (
                    self.path in ("sim/interlocks.py", "sim/test_interlocks.py")
                    and ast.unparse(node.value) in ("self", "meter")
                )
            )
        ):
            self.hit(node, "B1", f"reads {node.attr}")
        elif self.role == "policy" and node.attr in PLANT_HANDLES:
            self.hit(node, "B1", f"touches plant handle .{node.attr}")
        if node.attr.endswith("EQ_CONNECT"):
            self.hit(node, "B2", f"connect equality ({node.attr})")
        if B2_WORD.search(node.attr) and id(node) not in self.rigid_ids:
            self.hit(node, "B2", f"{B2_WORD.pattern} ({node.attr})")
        self.generic_visit(node)

    def visit_Name(self, node):
        if B2_WORD.search(node.id):
            self.hit(node, "B2", f"{B2_WORD.pattern} ({node.id})")

    def visit_Constant(self, node):
        if self._decision() and node.value in ("leak", "air_cut", "support_fault"):
            self.hit(node, "B1", "injected fault label in decision code")
        if isinstance(node.value, str) and id(node) not in self.docs and B2_WORD.search(node.value):
            self.hit(node, "B2", f"{B2_WORD.pattern} in a string")

    # Dependency isolation -------------------------------------------------------------------------------------
    def _module(self, node, dotted):
        parts = dotted.split(".")
        top = parts[0]
        if self.path in {ENCLOSURE, ENCLOSURE_TEST} and top not in {
            "argparse",
            "hashlib",
            "json",
            "itertools",
            "pathlib",
            "xml",
            "numpy",
            "unittest",
            "validation",
        }:
            self.hit(node, "D2", "offline geometry audit only")
            return
        if self.path in {MIX_VIEWS, PANEL_VIEWS} and top not in {
            "hashlib",
            "io",
            "json",
            "pathlib",
            "numpy",
            "mujoco",
            "PIL",
            "sim",
        }:
            self.hit(node, "D2", "only the fixed public fixture and local image libraries")
            return
        if self.path in ARM_LIBS and top not in ARM_LIBS[self.path]:
            self.hit(node, "D2", "NERO assembly and open-loop trials run in isolation")
            return
        if self.path in CELL_LIBS and top not in CELL_LIBS[self.path]:
            self.hit(node, "D2", "unexpected isolated experiment dependency")
            return
        if (
            self.path == BAG_NATIVE
            and top == "sim"
            and ast.unparse(node)
            not in {"from sim import nero, nero_soft_grip_trial", "from sim.pb_live import face_distance"}
        ):
            self.hit(node, "D2", "native contact witness must reuse the original trial and point to face distance")
            return
        if (
            self.path == BAG_PROBE
            and top == "sim"
            and not (
                isinstance(node, ast.ImportFrom)
                and node.module == "sim"
                and all(
                    a.name in {"nero_soft_grip", "nero_soft_grip_score", "nero_press", "nero_outfeed"}
                    for a in node.names
                )
            )
            and ast.unparse(node) != "from sim.pb_live import face_distance"
        ):
            self.hit(node, "D2", "static bag audit only shares the point to face distance helper from pb_live")
            return
        if (
            self.path == SOFT_SCORE
            and top == "sim"
            and (
                not isinstance(node, ast.ImportFrom)
                or node.module != "sim.pb_live"
                or any(a.name not in {"crossed", "face_distance"} for a in node.names)
            )
        ):
            self.hit(node, "D2", "only pure bag geometry is shared with the audit")
            return
        if (
            self.path == SOFT_AUDIT
            and top == "validation"
            and ast.unparse(node)
            not in {
                "from validation.enclosure import crossed, point_face",
                "from validation.nero import digest, rotations, world_wrench",
            }
        ):
            self.hit(node, "D2", "only offline geometry and wrench helpers")
            return
        if self.path == CELL_FEED and top == "sim" and ast.unparse(node) != "from sim.mixed_feed import layer_xml":
            self.hit(node, "D2", "feed generator may only import the passive layer builder")
            return
        if self.path in INSTANCE_LIBS and top not in INSTANCE_LIBS[self.path]:
            self.hit(node, "D2", "unexpected camera experiment dependency")
            return
        if self.path in DELTA_LIBS and top not in DELTA_LIBS[self.path]:
            self.hit(node, "D2", "independent contact archive dependencies only")
            return
        if self.path in CODEC_LIBS and top not in CODEC_LIBS[self.path]:
            self.hit(node, "D2", "codec may only use reviewed local byte-processing libraries")
            return
        if self.path == FILM and top not in {
            "functools",
            "hashlib",
            "io",
            "json",
            "sys",
            "pathlib",
            "numpy",
            "PIL",
            "nero_raw",
        }:
            self.hit(node, "D2", "only reviewed frame and font dependencies")
        if self.path in MESH_IMPORTS and top in {"subprocess", "ctypes", "os", "shutil", "pickle", "runpy", "socket"}:
            self.hit(node, "D2", "offline mesh reader may not launch programs or alter inputs")
            return
        if self.path == B7 and top == "scipy" and ast.unparse(node) != "from scipy.optimize import linprog":
            self.hit(node, "D2", "only the offline static equilibrium LP is registered")
            return
        if self.path in STOCK and top not in (sys.stdlib_module_names | self.deps):
            self.hit(node, "D2", "stock model probe may not import project code")
            return
        if top == "research" or "clones" in parts:
            if not self.path.startswith("research/") or "/".join(parts[:2]) + ".py" in STOCK:
                self.hit(node, "D1", f"imports {dotted}")
            return
        sibling = (ROOT / self.dir / (top + ".py")).exists() or (ROOT / self.dir / top / "__init__.py").exists()
        if self.dir != Path(".") and sibling:
            target = (self.dir / (top + ".py")).as_posix()
        elif top in PACKAGES:
            target = "/".join(parts[:2]) + ".py" if len(parts) > 1 else top + "/"
        elif (ROOT / (top + ".py")).exists():
            target = top + ".py"
        elif found := [d for d in (*SIM_ENV, "render") if (ROOT / d / (top + ".py")).exists()]:
            target = f"{found[0]}/{top}.py"  # another directory put on sys.path
        elif top in sys.stdlib_module_names or top == "__future__":
            return
        else:
            if top not in self.deps:
                self.hit(node, "D3", f"{top} is not declared for the {self.env} environment")
            elif self.role == "policy" and top not in POLICY_THIRD_PARTY:
                self.hit(node, "D2", f"policy-role module imports {top}")
            return
        if self.path in (FILM, REPLAY_FILM) and target == RAW and ast.unparse(node) == "import nero_raw as nr":
            return
        if env_of(target)[0] != self.env:
            self.hit(node, "D2", f"{dotted} belongs to the {env_of(target)[0]} environment, not {self.env}")
        elif self.path in OFFLINE_IMPORTS or target in OFFLINE_IMPORTS:
            if target not in OFFLINE_IMPORTS.get(self.path, set()):
                self.hit(node, "D2", "isolated experiment cannot exchange project code")
        elif self.path == REPLAY_TEST and target == REPLAY:
            return
        elif self.path in {REPLAY, REPLAY_TEST} or target in {REPLAY, REPLAY_TEST}:
            self.hit(node, "D2", "only synthetic tests may import the standalone verifier")
        elif self.path in MESH_IMPORTS or target in MESH_IMPORTS:
            if target not in MESH_IMPORTS.get(self.path, set()):
                self.hit(node, "D2", "offline feed reconstruction may only import reviewed helpers")
        elif self.path in STOCK or target in STOCK:
            self.hit(node, "D2", "stock model probe must run in isolation")
        elif self.path == MIXED_TEST and target == MIXED:
            return
        elif self.path in {MIXED, MIXED_TEST} or target in {MIXED, MIXED_TEST}:
            self.hit(node, "D2", "offline mixed-feed audit accepts only data files, not project imports")
        elif self.path == FEED_TEST and target == FEED:
            return
        elif self.path in {FEED, FEED_TEST} or target in {FEED, FEED_TEST}:
            self.hit(node, "D2", "mixed feed is standalone and only its own test may import it")
        elif self.path == "evaluation/capture.py":
            self.hit(node, "D2", "standalone witness cannot import project code")
        elif target == "evaluation/capture.py" and self.path != "evaluation/test_capture.py":
            self.hit(node, "D2", "only synthetic tests may import the independent witness")
        elif target == "evaluation/sealed.py" and self.path not in {
            "evaluation/prepare.py",
            "evaluation/test_sealed.py",
        }:
            self.hit(node, "D2", "only the preparation process or synthetic tests may import the sealed assessor")
        elif self.path == "evaluation/sealed.py" and target not in {"evaluation/grade.py", "evaluation/dataset.py"}:
            self.hit(node, "D2", "sealed assessment must not import a station or operator")
        elif self.path in {"evaluation/support_audit.py", "evaluation/line_audit.py"} and target.startswith(
            ("sim/", "cockpit/", "runner/")
        ):
            self.hit(node, "D2", "physical assessment must not import control or station code")
        elif target == "perception/station_projection.py" and self.path not in {
            "perception/test_projection.py",
            "perception/optics.py",
        }:
            self.hit(node, "D2", "offline projection bounds cannot inform station decisions")
        elif target == "perception/optics.py":
            self.hit(node, "D2", "offline optics must not inform station decisions")
        elif target == "runner/segment.py":
            self.hit(node, "D2", "plant segment must run in a separate process")
        elif any(target.startswith(d) and not self.path.startswith(d) for d in ISOLATED):
            self.hit(node, "D2", f"only {target.split('/')[0]}/ may import {target}: offline output must not feed back")
        elif self.role == "policy" and role(target) != "policy":
            self.hit(node, "D2", f"policy-role module imports {role(target)}-role {target}")

    def _foreign(self, prefix):
        """A directory this file may not put on sys.path: another environment or an offline-only tree."""
        if prefix in ISOLATED:
            return not self.path.startswith(prefix)
        return env_of(prefix + "x.py")[0] != self.env

    def visit_Import(self, node):
        for a in node.names:
            self._module(node, a.name)

    def visit_ImportFrom(self, node):
        if node.level:
            if node.level > len(self.dir.parts):
                self.hit(node, "D2", "relative import escapes the project package")
                return
            prefix = ".".join(self.dir.parts[: len(self.dir.parts) - node.level + 1])
            if node.module:
                self._module(node, f"{prefix}.{node.module}")
            else:
                for a in node.names:
                    self._module(node, f"{prefix}.{a.name}")
            return
        if (
            self.path == "runner/segment.py"
            and node.module == "evaluation.faults"
            and len(node.names) == 1
            and node.names[0].name == "FaultHook"
            and node.names[0].asname is None
        ):
            return
        if node.module in PACKAGES:
            for a in node.names:
                self._module(node, f"{node.module}.{a.name}")
        else:
            self._module(node, node.module)


# Standalone feed experiments measure raw motion. Only the open-loop drive may access actuator handles.
FEED_DRIVE = {
    "model.flg_surfacevel = 1",
    "model.geom_surfacevel[model.geom('belt').id, 0] = speed",
    "if model.nu:\n    data.ctrl[0] = load",
}
FEED_PRIVATE = PRIVATE_LABELS | {"truth", "route", "routes", "faults", "destination"}


def single_frame_checks(visitor, tree):
    """Packet numbers name files only. Pixel processing may not access audit modules or files."""
    allowed = set()
    for fn in tree.body:
        if not isinstance(fn, ast.FunctionDef):
            continue
        if fn.name == "infer" and ast.unparse(fn.args) != "gray, depth, focal":
            visitor.hit(fn, "B1", "single-camera inference accepts gray, depth and focal only")
        for n in ast.walk(fn):
            if (
                isinstance(n, ast.Name)
                and n.id in {"ROOT", "index", "path", "pathlib", "open", "getattr", "__import__"}
                and fn.name not in {"main", "read_packet"}
            ):
                visitor.hit(n, "B1", "no file or frame identity in prediction")
            if isinstance(n, ast.Call) and (fn.name, ast.unparse(n)) in {
                ("read_packet", "np.load(path, allow_pickle=False)"),
                ("infer", "decoder.decode(strip, None, None)"),
            }:
                allowed.add(n)
    for n in ast.walk(tree):
        if isinstance(n, ast.Call) and _attr(n.func) in {"load", "decode"} and n not in allowed:
            visitor.hit(n, "B1", "only the anonymous packet and its unmodified strip may be read")
        if (
            isinstance(n, ast.Attribute)
            and isinstance(n.value, ast.Name)
            and n.value.id == "unwrap"
            and n.attr not in {"fit", "basis", "complete"}
        ):
            visitor.hit(n, "D2", "use frozen geometry helpers only")
        if (
            isinstance(n, ast.Constant)
            and isinstance(n.value, str)
            and re.search(r"SA[0-9]{8}|drum_calibration|dual_scores|\.png|^truth$|^angle$|^kind$", n.value)
        ):
            visitor.hit(n, "B1", "no answer, pose or original readings in prediction")
        if isinstance(n, ast.Attribute) and n.attr in {
            "read_text",
            "read_bytes",
            "fromfile",
            "loadtxt",
            "genfromtxt",
            "open",
        }:
            visitor.hit(n, "D2", "no auxiliary file inputs")


def drum_checks(visitor, tree):
    """Only a native full frame goes from acquisition to the image-only decoder."""
    reads = []
    for loop in ast.walk(tree):
        if isinstance(loop, ast.For):
            for a, b in zip(loop.body, loop.body[1:], strict=False):
                if (
                    ast.unparse(a) == "gray, texel = capture(angle, focal, texture)"
                    and ast.unparse(b) == "read = m.decode_pixels(gray)"
                ):
                    reads.append(b)
    if len(reads) != 1:
        visitor.hit(tree.body[0] if tree.body else ast.Pass(lineno=1), "B1", "expected one immediate full-frame decode")
    allowed = {n for read in reads for n in ast.walk(read)}
    for node in ast.walk(tree):
        if node in allowed:
            continue
        if isinstance(node, ast.Attribute) and node.attr in {
            "decoder",
            "decode",
            "decode_pixels",
            "run",
            "infer",
            "assign",
            "dual_capture",
            "observation",
            "resize",
            "crop",
            "rotate",
            "transform",
        }:
            visitor.hit(node, "B1", "calibration must not transform frames, rerun stages or bypass the decoder")
        if (
            isinstance(node, ast.Assign)
            and any(ast.unparse(t) == "OUT" for t in node.targets)
            and ast.unparse(node.value) != "pathlib.Path(__file__).resolve().parent / 'out/drum_calibration'"
        ):
            visitor.hit(node, "D2", "calibration has an independent output directory")


def visibility_checks(visitor, tree):
    """Read frozen predictions. The only new files are independent audit tables."""
    fields = {
        "CAM",
        "CODES",
        "DUAL",
        "GRID",
        "N",
        "SIDE",
        "TAGS",
        "UV",
        "check_packets",
        "load_record",
        "observation",
        "rotation",
    }
    permitted = {id(n.value) for n in ast.walk(tree) if isinstance(n, ast.Attribute) and n.attr in fields}
    for node in ast.walk(tree):
        if (
            isinstance(node, (ast.Import, ast.ImportFrom))
            and "mixed_sensor" in ast.unparse(node)
            and ast.unparse(node) != "from perception import mixed_sensor as m"
        ):
            visitor.hit(node, "D2", "use only qualified observation helpers")
        if isinstance(node, ast.Name) and node.id == "m" and id(node) not in permitted:
            visitor.hit(node, "D2", "audit sensor module cannot escape")
        if isinstance(node, ast.Attribute):
            if node.attr in {"decoder", "decode", "decode_pixels", "dual_capture", "infer", "assign"} or (
                isinstance(node.value, ast.Name) and node.value.id == "m" and node.attr not in fields
            ):
                visitor.hit(node, "D2", "visibility cannot rerun inference or generate camera packets")
        if isinstance(node, ast.Call):
            name = ast.unparse(node.func).split(".")[-1]
            if name in {
                "save",
                "savez",
                "savez_compressed",
                "tofile",
                "write_text",
                "write_bytes",
                "rename",
                "replace",
                "unlink",
                "open",
                "mkdir",
            } and ast.unparse(node) not in {
                "Image.open(path)",
                "OUT.mkdir()",
                "(OUT / f'{name}.csv').open('x')",
            }:
                visitor.hit(node, "D2", "only new visibility tables may be written")
        if isinstance(node, ast.Name) and node.id == "OUT" and isinstance(node.ctx, ast.Store):
            if not any(
                isinstance(stmt, ast.Assign)
                and node in stmt.targets
                and ast.unparse(stmt) == "OUT = m.DUAL / 'visibility'"
                for stmt in tree.body
            ):
                visitor.hit(node, "D2", "visibility output must be separate from prediction files")


def instance_checks(visitor, tree):
    """Keep assignment independent of geometry owners, labels, frame numbers and presentation media."""
    allowed = set()
    unwrap = visitor.path == UNWRAP
    entry = "infer" if unwrap else "assign"
    decode = (
        "read = decoder.decode(strip, None, None)"
        if unwrap
        else ("reads = [decoder.decode(top, None, None), decoder.decode(side, None, None)]")
    )
    for fn in tree.body:
        if not isinstance(fn, ast.FunctionDef):
            continue
        if fn.name == "main":
            for n in ast.walk(fn):
                if isinstance(n, ast.FormattedValue) and ast.unparse(n.value) == "index":
                    allowed.add(n.value)
        if fn.name != entry:
            continue
        if ast.unparse(fn.args) != "top, top_depth, side, side_depth":
            visitor.hit(fn, "B1", "assignment takes two image/depth pairs only")
        for stmt in ast.walk(fn):
            if isinstance(stmt, ast.Assign) and ast.unparse(stmt) == decode:
                allowed.update(ast.walk(stmt))
    for n in ast.walk(tree):
        if n in allowed:
            continue
        if isinstance(n, ast.ImportFrom) and n.module and n.module.split(".")[0] == "numpy":
            visitor.hit(n, "D2", "camera stages must use qualified NumPy operations")
        if isinstance(n, ast.Call) and _attr(n.func) == "read_packet":
            if ast.unparse(n) != "instances.read_packet(instances.ROOT / 'input' / f'{index:02d}.npz')":
                visitor.hit(n, "D2", "unwrap only the original registered packet")
        if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Load) and n.id == "index":
            visitor.hit(n, "B1", "packet number may only name files")
        if isinstance(n, ast.Name) and n.id in {
            "decoder",
            "CODES",
            "entities",
            "TAGS",
            "owner",
            "truth",
            "labels",
            "projected",
            "visible",
        }:
            visitor.hit(n, "B1", "no scene ownership or alternate decoder input")
        if isinstance(n, ast.alias) and "decoder" in n.name.split(".") and (n.name != "decoder" or n.asname):
            visitor.hit(n, "B1", "do not alias the pixel decoder")
        if isinstance(n, ast.ImportFrom) and "decoder" in (n.module or "").split("."):
            visitor.hit(n, "B1", "do not bypass the pixel decoder interface")
        if isinstance(n, ast.Attribute) and n.attr in {"decoder", "decode", "owner", "projected", "visible"}:
            visitor.hit(n, "B1", "assignment requires registered pixel measurements")
        if (
            isinstance(n, ast.Constant)
            and isinstance(n.value, str)
            and re.search(
                r"SA[0-9]{8}|render/|dual_scores|mixed_feed|^audit$|^entities$|"
                r"\.(?:mp4|mov|avi|png|jpe?g)\b|^(?:owner|visible|truth|projected|labels)$",
                n.value,
                re.I,
            )
        ):
            visitor.hit(n, "B1", "no expected codes, material truth or video frames")
        if (
            isinstance(n, ast.Call)
            and ast.unparse(n.func).split(".")[-1] == "load"
            and (unwrap or ast.unparse(n) != "np.load(path, allow_pickle=False)")
        ):
            visitor.hit(n, "D2", "no alternate archive source")
        if isinstance(n, ast.Call) and ast.unparse(n.func).split(".")[-1] in {
            "open",
            "read_bytes",
            "read_text",
            "fromfile",
            "loadtxt",
            "genfromtxt",
            "__import__",
            "exec",
            "eval",
        }:
            visitor.hit(n, "D2", "only the four-array archive may be read")


def sensor_checks(visitor, tree):
    """Only a detached image goes from the offline scene to the shared reader."""
    allowed = set()
    wrapper = ast.parse("def decode_pixels(rgb): return decoder.decode(rgb, None, None)").body[0]
    capture = "rgb, visible, projected = capture(xml, faces, data, step, paper, control)"
    for node in ast.walk(tree):
        if (
            isinstance(node, ast.Constant)
            and isinstance(node.value, str)
            and re.search(r"render/|\.(?:mp4|mov|avi|webm)\b", node.value, re.I)
        ):
            visitor.hit(node, "B1", "presentation media cannot supply observations")
        if isinstance(node, ast.Call) and _attr(node.func) in {"savez", "savez_compressed"}:
            if (
                ast.unparse(node)
                != "np.savez_compressed(stream, top=top, top_depth=top_depth, side=side, side_depth=side_depth)"
            ):
                visitor.hit(node, "B1", "dual camera packets must exclude owner maps and scene data")
        if isinstance(node, ast.Call) and ast.unparse(node.func) == "Image.open":
            if (
                len(node.args) != 1
                or not isinstance(node.args[0], ast.Call)
                or ast.unparse(node.args[0].func) != "labels.make_label"
            ):
                visitor.hit(node, "B1", "offline image sources are limited to generated labels")
        if isinstance(node, ast.FunctionDef) and node.name == "decode_pixels":
            if ast.dump(node) != ast.dump(wrapper):
                visitor.hit(node, "B1", "decoder must receive only image pixels and empty metadata")
            allowed.update(ast.walk(node))
        if isinstance(node, ast.For):
            for prev, stmt in zip(node.body, node.body[1:], strict=False):
                if ast.unparse(prev) == capture and ast.unparse(stmt) == "read = decode_pixels(rgb)":
                    allowed.update(ast.walk(stmt))
    for node in ast.walk(tree):
        if node in allowed:
            continue
        if isinstance(node, ast.ImportFrom) and "decoder" in (node.module or "").split("."):
            visitor.hit(node, "B1", "no direct decoder function import")
        if isinstance(node, ast.Name) and node.id in {"decoder", "decode_pixels"}:
            visitor.hit(node, "B1", "decode only the immediately preceding capture")
        if (
            isinstance(node, ast.alias)
            and "decoder" in node.name.split(".")
            and (node.name != "decoder" or node.asname)
        ):
            visitor.hit(node, "B1", "use the reviewed decoder import")
        if isinstance(node, ast.Attribute) and node.attr in {"decoder", "decode"}:
            visitor.hit(node, "B1", "do not bypass the image-only wrapper")


# Reviewed diagnostic boundaries, independent of edits to reports and unrelated feed cases.
ENGINE = {
    "layer_mesh": "e1a07ccf185974a4c9288d7836f25924dbdc06377ec3ac1ffc83143f0f7be411",
    "layer": "29258a19b57962534043b35e2ce15db765d47aab6932dfd1d2cae074384fd707",
    "layer_xml": "4f2b83aee410d9558dbfb700a4cfc4707215517b778061c008abbd2b159ac1bc",
    "grid_xml": "59f4ca523c48a2e84881f514eeb8be3f83e8d5a3fd8630390a4cdb47d90e69c7",
    "common_ids": "8e3906adbff0c2312f00eca010cb966c7aa5c582691301d5055b4f67ee9e6829",
    "grid_metrics": "8f0f872401852681e5e8447111dd9ae8928acf16156aaf320ac1e6d86171e0b5",
    "grid_matrix": "5acf3ef43e1cf20dc48d652d21aa138b7ca4a1ac2718ed6d29528119526e2a54",
    "solver_matrix": "e55d24fe93e5de78fe8468504ac502353875b5a51b849ef033ffae911400024e",
    "solver_run": "05c7da4a3c2137addc9512e5db4aa144721e6f83fe257941e4f777ea69ffa09a",
    "reduce_witness": "181193ca03c952079ba5a1b9fabffb02e6ec24146ed3cafba8800c4404ca8662",
    "packet_metrics": "c6e92475c4abce6d352dc4ac1cbe9174dfd60ab05ead264c18aad74ec612f1cc",
    "benchmark": "e054e152b087e73d04993522058584b8ecaeb7fb5ca6d7bba6489e8cf5ad6d48",
    "start": "f7f6ecfddb0b3990d689d689db00eed3ec52316cca03edcbb2947c844eb5d707",
    "solver_xml": "fdfc6a3e63322642899800cd4eae94efe488a9dc83a1bbe520fd97a83bddc1e6",
    "island_stats": "41a13b7b234911d3cfd4d31497597d8aa5ad5b5a08679c515c40c3f018bd5ae1",
    "tight_pb": "adae4793a12fe922d7ff3f760d1ff02ec5edf342eb45b90c3916fcdd4a350e57",
    "micro": "bacfebf01f1d25bd21aa476c2c63656e03bd8f4459acce3d98ee3918999c7119",
    "record": "b992cbea2259981e3765df0177e9f14b7313721f4884e91ae33a776ee62554f7",
    "switch_ccd": "d2fa71edd65f7cd3730fd05eb795ccc5ff1d3b60a5df5740b63d72ac9ba1e1ab",
    "contact_window": "775cb0a369adf9ee93feffb18b18ea68c011018636dcebee3b0c7089f33081c0",
    "engine_times": "75fcc7080cb766d346639b1cc8522d14e23b60f3047e97a357b68bde6772ed3b",
    "engine_probe": "b3a2f9fcb8c925701074bf53d55087bb067aa8e382310244326a25d283cbcb37",
}


def engine_checks(visitor, tree, source):
    reviewed = set()
    for fn in tree.body:
        if not isinstance(fn, ast.FunctionDef):
            continue
        if fn.name == "record" and not any(a.arg == "probe" for a in fn.args.kwonlyargs):
            continue
        if fn.name in ENGINE:
            digest = hashlib.sha256(ast.get_source_segment(source, fn).encode()).hexdigest()
            if fn.decorator_list or digest != ENGINE[fn.name]:
                visitor.hit(fn, "B4", f"review diagnostic guards in {fn.name}")
            else:
                reviewed.update(ast.walk(fn))
    for node in ast.walk(tree):
        if node in reviewed:
            continue
        if isinstance(node, ast.Name) and node.id == "switch_ccd":
            visitor.hit(node, "B4", "only the isolated prefix may switch CCD options")
        if isinstance(node, ast.Attribute) and node.attr == "set_mjcb_time":
            visitor.hit(node, "B4", "timer callback requires isolated installation and cleanup")
        if (
            isinstance(node, ast.Call)
            and ast.unparse(node.func) == "record"
            and any(kw.arg in {"probe", None} for kw in node.keywords)
        ):
            visitor.hit(node, "B4", "probe is restricted to the diagnostic entry point")


def feed_checks(visitor, tree):
    allowed = set()
    for fn in tree.body:
        if visitor.path != FEED or not isinstance(fn, ast.FunctionDef):
            continue
        if fn.name == "record":
            # The belt setting comes from the run. The ram schedule depends only on the step index.
            schedule = "stroke = 0.0 if speed else min(0.07, max(0, min(i - 400, 1400 - i) * 0.00024))"
            settings = {schedule, "i = frame // substeps", "substeps = round(DT / dt)", "dt = m.opt.timestep"}
            allowed.update(n.target for n in ast.walk(fn) if isinstance(n, ast.comprehension))
            for n in ast.walk(fn):
                if isinstance(n, ast.Assign) and ast.unparse(n) in settings:
                    allowed.add(n.targets[0])
                if (
                    isinstance(n, ast.Name)
                    and n.id in {"speed", "stroke", "i", "substeps", "dt"}
                    and isinstance(n.ctx, ast.Store)
                ):
                    if n not in allowed:
                        visitor.hit(n, "B1", "review open-loop belt and plate schedule")
                if isinstance(n, ast.Call) and ast.unparse(n) == "drive(m, d, speed, stroke)":
                    allowed.add(n.func)
        if fn.name == "drive":
            for stmt in fn.body:
                if ast.unparse(stmt) in FEED_DRIVE:
                    allowed.update(ast.walk(stmt))
                elif not (isinstance(stmt, ast.Expr) and id(stmt.value) in visitor.docs):
                    visitor.hit(stmt, "B1", "drive must only pass through open-loop settings")
        if fn.name == "layer_xml":
            layers = [
                ast.unparse(n) for n in ast.walk(fn) if isinstance(n, ast.Call) and ast.unparse(n.func) == "layer"
            ]
            if layers != [
                "layer(root, kind, 'outer', 0.03, False, coarse)",
                "layer(root, kind, 'inner', 0.15 if kind == 'PB' else 0.11, rigid, coarse)",
            ]:
                visitor.hit(fn, "B2", "require separate inner and outer models")
        if fn.name == "layer":
            calls = [ast.unparse(n) for n in ast.walk(fn) if isinstance(n, ast.Call)]
            required = {
                "free(world, 'inner_shell', center)",
                "ET.SubElement(world, 'body', pos=vec(center + p), name=f'{name}{i}')",
                "ET.SubElement(b, 'joint', type='slide', axis=vec(axis))",
                "ET.SubElement(b, 'site', name=f'{name}_n{i}', size='.0001')",
                "ET.SubElement(t, 'site', site=f'{name}_n{i}')",
            }
            if not required.issubset(calls) or sum("'site'" in c for c in calls) != 2:
                visitor.hit(fn, "B2", "each layer needs independent bodies and same-layer spring endpoints")
            for n in ast.walk(fn):
                if isinstance(n, ast.keyword) and n.arg == "body" and ast.unparse(n.value) != "bodies":
                    visitor.hit(n, "B2", "flex must use its own bodies")
        if fn.name in {"free", "bag", "build"}:
            calls = [n for n in ast.walk(fn) if isinstance(n, ast.Call)]
            if fn.name == "free" and not any(ast.unparse(n) == "ET.SubElement(b, 'freejoint')" for n in calls):
                visitor.hit(fn, "B2", "independent parcels require a free joint")
            if fn.name == "bag" and not any(
                ast.unparse(n.func) == "free"
                and len(n.args) >= 2
                and ast.unparse(n.args[0]) == "world"
                and ast.unparse(n.args[1]) == "'cargo'"
                for n in calls
            ):
                visitor.hit(fn, "B2", "cargo must be independent of the shell")
            for call in calls:
                for kw in call.keywords:
                    if kw.arg == "site" and ast.unparse(kw.value) != "f'n{i}'":
                        visitor.hit(kw, "B2", "elastic links may only join skin vertices")
    for node in ast.walk(tree):
        if node in allowed or id(node) in visitor.docs:
            continue
        if isinstance(node, ast.Constant) and isinstance(node.value, str):
            value = node.value
            if value in {"connect", "equality", "attach", "pin"} or re.search(
                r"<\s*(?:equality|connect|attach|pin)\b", value, re.I
            ):
                visitor.hit(node, "B2", "no object binding in mixed-feed MJCF")
        elif isinstance(node, ast.Attribute):
            value = node.attr
        elif isinstance(node, ast.Name):
            value = node.id
        else:
            continue
        if value == "drive" and isinstance(node, ast.Name):
            visitor.hit(node, "B1", "only record may call the open-loop drive with speed and stroke")
        if value in FEED_PRIVATE:
            visitor.hit(node, "B1", "mixed feed cannot consume private labels")
        if value in {"add_equality", "attach_body", "eq_active0", "ctrl", "geom_surfacevel", "flg_surfacevel"}:
            visitor.hit(node, "B2", "object binding or actuator access outside reviewed drive")


def face_private_lines(visitor, tree):
    """The bilateral geometry probe can only forward a newly allocated static pose."""
    allowed = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.FunctionDef) and node.name == "fk" and not node.decorator_list:
            if ast.unparse(node.args) == "model, q" and [ast.unparse(stmt) for stmt in node.body] == [
                "data = m.MjData(model)",
                "data.qpos[:] = q",
                "m.mj_forward(model, data)",
                "return data",
            ]:
                allowed.add(node.body[1].lineno)
        if isinstance(node, ast.Attribute) and (
            node.attr.startswith(("mj_step", "mj_reset", "mj_integrate", "set_mjcb", "mj_setState"))
            or node.attr in {"ctrl", "mj_Euler", "mj_RungeKutta", "mj_implicit"}
        ):
            visitor.hit(node, "B2", "static geometry cannot actuate, integrate or reset")
        if (
            isinstance(node, (ast.ImportFrom, ast.Import))
            and "mujoco" in ast.unparse(node)
            and ast.unparse(node) != "import mujoco as m"
        ):
            visitor.hit(node, "D2", "use only the reviewed static MuJoCo import")
    return allowed


def nero_private_lines(visitor, tree):
    """Only static FK has a private pose sweep. Never let that state enter a step."""
    allowed = set()
    for fn in tree.body:
        if not isinstance(fn, ast.FunctionDef) or fn.name not in {"static_fk", "empty_cycle"}:
            continue
        if ast.unparse(fn.body[0]) != "data = m.MjData(model)":
            visitor.hit(fn, "B2", "stock probe requires fresh data")
            continue
        if fn.name == "static_fk":
            for node in ast.walk(fn):
                if isinstance(node, ast.Assign) and ast.unparse(node) == "data.qpos[-2:] = [q, -q]":
                    allowed.add(node.lineno)
                if isinstance(node, ast.Attribute) and node.attr.startswith("mj_step"):
                    visitor.hit(node, "B2", "static FK cannot step the model")
    return allowed


def _pragmas(src):
    out = {}
    for tok in tokenize.generate_tokens(io.StringIO(src).readline):
        if tok.type == tokenize.COMMENT and (m := PRAGMA.match(tok.string)):
            out[tok.start[0]] = PRAGMA_FULL.fullmatch(m.group(1))
    return out


def rs_checks(visitor, tree):
    """Only the empty OEM rig may receive the four reviewed control phases."""
    imports = {"import json", "from pathlib import Path", "import mujoco as m", "import numpy as np"}
    scene = visitor.path == RS_SCENE
    xml = "rs_grasp_scene.xml" if scene else "rs_arm.xml"
    setup = ["history = []"]
    if scene:
        setup.append("pairs = set()")
    setup.append("count = round((0.85 if force else 0.15) / model.opt.timestep)")
    init = [
        f"path = Path(__file__).parent / 'work/b7/rs/Rebot_Arm_description/RS/mjcf/{xml}'",
        "model = m.MjModel.from_xml_path(str(path))",
        "data = m.MjData(model)",
        "m.mj_forward(model, data)",
    ]
    cycle = [
        "data.ctrl[:6] = data.qfrc_bias[:6]",
        "data.ctrl[6] = force",
        "m.mj_step(model, data)",
        "m.mj_forward(model, data)",
    ]
    permitted = set()
    for fn in tree.body:
        if not isinstance(fn, ast.FunctionDef) or fn.name != "main":
            continue
        if [ast.unparse(s) for s in fn.body[:4]] != init:
            visitor.hit(fn, "B2", "require stock RS XML and fresh empty data")
            continue
        for loop in fn.body:
            if not isinstance(loop, ast.For) or ast.unparse(loop.target) != "force":
                continue
            if ast.unparse(loop.iter) != "(2.0, 0.0, -2.0, 0.0)" or len(loop.body) != len(setup) + 3:
                continue
            step = loop.body[len(setup)]
            if (
                isinstance(step, ast.For)
                and ast.unparse(step.iter) == "range(count)"
                and [ast.unparse(s) for s in loop.body[: len(setup)]] == setup
                and [ast.unparse(s) for s in step.body[:4]] == cycle
            ):
                for stmt in (*fn.body[:4], *step.body[:4]):
                    permitted.update(ast.walk(stmt))
    for n in ast.walk(tree):
        if n in permitted:
            continue
        if isinstance(n, (ast.Import, ast.ImportFrom)) and ast.unparse(n) not in imports:
            visitor.hit(n, "D2", "RS only permits the reviewed offline imports")
        if isinstance(n, (ast.Attribute, ast.Subscript)) and isinstance(n.ctx, (ast.Store, ast.Del)):
            visitor.hit(n, "B2", "RS may only compensate the arm and command the unloaded gripper")
        if isinstance(n, ast.Attribute) and (ast.unparse(n.value) == "m" and n.attr != "__version__"):
            visitor.hit(n, "B2", "unreviewed RS model or integration operation")


def arm_checks(v, tree):
    """Only isolated single-arm planning and static FK checks may set private joint state."""
    private = {
        (ARM, "gravity"): {"self.scratch.qpos[:7] = q"},
        (ROUND_PLAN, "gaps"): {"data.qpos[:] = joints"},
        (OUTFEED, "clearance"): {"data.qpos[:] = joints"},
        (HANDOVER, "pose"): {"data.qpos[slots] = joints"},
        (PRESS, "pose"): {"self.data.qpos[:] = [*q, OPEN, -OPEN]"},
        (PRESS_TEST, "test_only_fingertips_meet_the_box"): {
            "data.qpos[slots] = arms",
            "data.qpos[fingers] = (0.05, -0.05, 0.05, -0.05)",
            "data.qpos[start + 2] = height",
        },
        (ARM_TEST, "test_reach_round_trip"): {"data.qpos[self.station.joints[side]] = q"},
        (ARM_TEST, "test_planned_paths_are_clear"): {
            "data.qpos[s.joints[side]] = q",
            "data.qpos[fingers] = (gap, -gap)",
        },
    }
    exceptions = set()
    rack_drive = None
    if v.path == RACK:
        candidates = [op for op in ast.walk(tree) if isinstance(op, ast.Attribute) and op.attr == "add_actuator"]
        expected = (
            "motor = assembly.add_actuator(name=DRIVE, trntype=m.mjtTrn.mjTRN_JOINT, target='rack_y', "
            "ctrllimited=True, ctrlrange=[-1.2, 1.2], forcelimited=True, forcerange=[-600, 600])"
        )
        for spec in tree.body:
            if (
                isinstance(spec, ast.FunctionDef)
                and spec.name == "spec"
                and len(candidates) == 1
                and len(spec.body) >= 3
            ):
                if [ast.unparse(op) for op in spec.body[:3]] == [
                    "assembly = nero.build(scene(), tr.MOUNTS)",
                    expected,
                    "motor.set_to_position(kp=40000, kv=4000)",
                ]:
                    rack_drive = candidates[0]
        if rack_drive is None:
            v.hit(
                candidates[0] if candidates else ast.Pass(lineno=1),
                "B2",
                "one force-limited external rack_y servo required",
            )
    for fn in ast.walk(tree):
        if not isinstance(fn, ast.FunctionDef):
            continue
        writes = private.get((v.path, fn.name), set())
        if (
            writes
            and v.path in {ARM_TEST, PRESS_TEST, HANDOVER, OUTFEED}
            and not any(isinstance(op, ast.Call) and ast.unparse(op.func) == "m.MjData" for op in ast.walk(fn))
        ):
            v.hit(fn, "B2", "static poses must allocate private data in this function")
        if v.path == F01_CAPTURE:
            for op in ast.walk(fn):
                if (
                    fn.name == "observe"
                    and isinstance(op, ast.Attribute)
                    and op.attr in TRUTH | PRIVATE_FIELDS | {"model", "data"}
                ):
                    v.hit(op, "B1", "only paired public exposures and receipt may drive localization")
                if isinstance(op, ast.Call):
                    name = _attr(op.func)
                    if name in {"advance", "step", "mj_step", "command", "belt"} and (
                        fn.name != "run" or ast.unparse(op) != "feed_transfer_trial.advance(cell, gate)"
                    ):
                        v.hit(op, "B2", "only the original transfer curtain may advance the cell")
                    if name in {"locate", "associate", "trigger"} and (
                        fn.name != "observe"
                        or ast.unparse(op)
                        not in {
                            "feed_read.locate(frame, receipt, step)",
                            "feed_read.associate(result, scan)",
                            "cell.trigger('feed_top', 1280, 800)",
                            "cell.trigger(result['lens'], 1280, 800)",
                        }
                    ):
                        v.hit(op, "B1", "only the public request selects a second camera")
        if v.path in {BAG_NATIVE, BAG_NATIVE_TEST}:
            steps = [n for n in fn.body if isinstance(n, ast.For) and ast.unparse(n.iter) == "enumerate(targets[:250])"]
            for op in ast.walk(fn):
                if isinstance(op, ast.Call) and _attr(op.func) in {
                    "command",
                    "step",
                    "mj_step",
                    "mj_step1",
                    "mj_step2",
                    "belt",
                    "program",
                    "run",
                    "capture",
                    "trigger",
                }:
                    if (
                        v.path == BAG_NATIVE_TEST
                        or fn.name != "capture"
                        or not (
                            ast.unparse(op) == "nero_soft_grip_trial.program(3.0)"
                            or len(steps) == 1
                            and op in ast.walk(steps[0])
                            and ast.unparse(op) in {"station.command(side, row[:7], row[7])", "station.step()"}
                        )
                    ):
                        v.hit(op, "B2", "only the original first 250 press targets may drive the contact witness")
                if isinstance(op, (ast.Assign, ast.AnnAssign, ast.AugAssign)):
                    targets = op.targets if isinstance(op, ast.Assign) else [op.target]
                    if any(_attr(a) in {"ctrl", "geom_surfacevel"} for t in targets for a in ast.walk(t)):
                        v.hit(op, "B4", "no raw overrides in the contact witness")
        if v.path == SOFT_RUN:
            for op in ast.walk(fn):
                if isinstance(op, ast.Call) and _attr(op.func) in {"step", "command", "belt", "mj_step"}:
                    if fn.name != "capture" or ast.unparse(op) not in {
                        "station.step()",
                        "station.command(side, row[:7], row[7])",
                    }:
                        v.hit(op, "B1", "only preplanned stock arm rows may drive the bag trial")
                if (
                    fn.name in {"knots", "program"}
                    and isinstance(op, ast.Attribute)
                    and op.attr in TRUTH | PRIVATE_FIELDS
                ):
                    v.hit(op, "B1", "no parcel state in bag programs")
        if v.path == TRANSFER and fn.name in {"plan", "program", "run"}:
            for call in ast.walk(fn):
                if isinstance(call, ast.Call) and ast.unparse(call.func) in {"analyze", "measure", "np.load"}:
                    v.hit(call, "B1", "transfer commands cannot consume offline measurements")
        if v.path == DOCK_RUN:
            for op in ast.walk(fn):
                if (
                    isinstance(op, ast.Call)
                    and _attr(op.func) == "mj_ray"
                    and (
                        fn.name != "sample" or ast.unparse(op) != "m.mj_ray(model, data, p, ray, None, True, -1, None)"
                    )
                ):
                    v.hit(op, "B1", "dock distances must include all geometry")
                if fn.name == "sample" and isinstance(op, ast.Attribute) and op.attr in TRUTH | PRIVATE_FIELDS:
                    v.hit(op, "B1", "dock observer only receives distances")
        if v.path in {H04, H04_CASE, H05_RUN}:
            for op in ast.walk(fn):
                if (
                    isinstance(op, ast.Attribute)
                    and op.attr in {"run", "mj_step", "mj_step1", "mj_step2", "step", "trigger", "command", "belt"}
                    and not (v.path in {H04, H05_RUN} and fn.name == "run" and ast.unparse(op) == "station.step")
                ):
                    v.hit(op, "B2", "only handover station.step in run")
                if isinstance(op, (ast.AugAssign, ast.AnnAssign)) and any(
                    isinstance(a, ast.Attribute) and a.attr in {"ctrl", "geom_surfacevel", "flg_surfacevel"}
                    for a in ast.walk(op.target)
                ):
                    v.hit(op, "B4", "no indirect handover control")
        if v.path in {WAIT_RUN, WAIT_MORE}:
            for op in ast.walk(fn):
                if isinstance(op, ast.Attribute) and (
                    op.attr
                    in {
                        "Operator",
                        "Station",
                        "gateway",
                        "command",
                        "step",
                        "mj_step",
                        "belt",
                        "select",
                        "confirm",
                        "run",
                        "take",
                        "allowed",
                    }
                    or (ast.unparse(op.value) == "operator" and op.attr not in {"Trace", "unchanged"})
                ):
                    v.hit(op, "B2", "passive waiting cannot issue requests or operate the station")
                if (
                    isinstance(op, ast.Call)
                    and _attr(op.func) in {"advance", "expose", "build"}
                    and (
                        fn.name != "run"
                        or ast.unparse(op)
                        not in {
                            "trial.build(1)" if v.path == WAIT_RUN else "trial.build(fixture)",
                            "feed_transfer_trial.advance(station, gate)",
                            "printed.expose(station.trigger, receipt, k)",
                        }
                    )
                ):
                    v.hit(op, "B2", "only the registered fixture and original exposure path")
                targets = (
                    op.targets
                    if isinstance(op, ast.Assign)
                    else [op.target]
                    if isinstance(op, (ast.AnnAssign, ast.AugAssign, ast.NamedExpr))
                    else []
                )
                if any(
                    (isinstance(a, ast.Attribute) and a.attr in {"ctrl", "geom_surfacevel", "flg_surfacevel"})
                    or (isinstance(a, ast.Name) and a.id == "command")
                    for t in targets
                    for a in ast.walk(t)
                ):
                    if fn.name != "run" or ast.unparse(op) not in {
                        "command = np.r_[planner.home(planner.press.Arm()), 0.0]",
                        "data.ctrl[:] = command",
                    }:
                        v.hit(op, "B4", "only the fixed home command may be applied")
        if v.path == OPERATOR:
            for op in ast.walk(fn):
                if (
                    isinstance(op, ast.Call)
                    and _attr(op.func)
                    in {"mj_step", "mj_step1", "mj_step2", "command", "belt", "step", "gateway", "serve_forever"}
                    and (fn.name, ast.unparse(op)) != ("advance", "station.step()")
                ):
                    v.hit(op, "B2", "only the reviewed station may advance")
                if isinstance(op, ast.Assign):
                    targets = op.targets
                elif isinstance(op, (ast.AnnAssign, ast.AugAssign, ast.NamedExpr)):
                    targets = [op.target]
                else:
                    continue
                if any(
                    isinstance(a, ast.Attribute)
                    and a.attr
                    in {"ctrl", "geom_surfacevel", "flg_surfacevel", "pos", "quat", "qpos0", "actuator_trnid"}
                    for t in targets
                    for a in ast.walk(t)
                ):
                    if fn.name != "advance" or ast.unparse(op) not in {
                        "data.ctrl[:] = command",
                        "model.geom_surfacevel[receivers, 0] = speeds",
                    }:
                        v.hit(op, "B4", "operator controls only in advance")
        if v.path in {PAIR_RUN, ISOLATED_RUN}:
            for op in ast.walk(fn):
                if fn.name == "sample" and isinstance(op, ast.Attribute) and op.attr in TRUTH | PRIVATE_FIELDS:
                    v.hit(op, "B1", "no truth in extended ranges")
                if (
                    isinstance(op, ast.Call)
                    and _attr(op.func) == "mj_ray"
                    and (
                        fn.name != "sample"
                        or ast.unparse(op)
                        != "m.mj_ray(model, data, np.array([x, sign * inlet.Y, z]), ray, None, True, -1, None)"
                    )
                ):
                    v.hit(op, "B1", "unfiltered range observation only")
                if (
                    isinstance(op, ast.Call)
                    and _attr(op.func) == "add_sensor"
                    and ast.unparse(op)
                    != (
                        "spec.add_sensor(name=key, type=m.mjtSensor.mjSENS_TOUCH, "
                        "objtype=m.mjtObj.mjOBJ_SITE, objname=key)"
                    )
                ):
                    v.hit(op, "B1", "only native site touch strips")
                if isinstance(op, ast.Call) and _attr(op.func) in {
                    "belt",
                    "step",
                    "mj_step",
                    "mj_step1",
                    "mj_step2",
                    "command",
                    "trigger",
                    "add_sensor",
                    "add_site",
                    "add_geom",
                    "add_body",
                    "add_freejoint",
                }:
                    if _attr(op.func).startswith("add_"):
                        if fn.name != "build":
                            v.hit(op, "B2", "assemble paired equipment before compilation")
                    elif (fn.name, ast.unparse(op)) not in {
                        ("tick", "self.cell.belt(feed)"),
                        ("tick", "self.cell.step()"),
                        ("photo", "self.cell.trigger('feed_top', 1280, 800)"),
                    }:
                        v.hit(op, "B2", "only the paired transport tick and top exposure")
                if isinstance(op, ast.Assign):
                    targets = op.targets
                elif isinstance(op, (ast.AnnAssign, ast.AugAssign, ast.NamedExpr)):
                    targets = [op.target]
                else:
                    continue
                if any(
                    isinstance(a, ast.Attribute)
                    and a.attr
                    in {"ctrl", "geom_surfacevel", "flg_surfacevel", "pos", "quat", "qpos0", "actuator_trnid"}
                    for t in targets
                    for a in ast.walk(t)
                ):
                    if (
                        fn.name == "build"
                        and isinstance(op, ast.Assign)
                        and len(targets) == 1
                        and ast.unparse(op) in {"parcel.pos = pos", "parcel.quat = quat"}
                    ):
                        continue
                    if (fn.name, ast.unparse(op)) not in {
                        ("tick", "data.ctrl[:] = np.r_[arm, position]"),
                        ("tick", "model.geom_surfacevel[self.ids, 0] = speeds"),
                        ("build", "model.flg_surfacevel = 1"),
                    }:
                        v.hit(op, "B4", "paired transport only accepts the reviewed belt and rack controls")
        if v.path == THREE_VERIFY:
            allowed = set()
            if fn.name == "integrate":
                for op in ast.walk(fn):
                    if isinstance(op, ast.keyword) and ast.unparse(op) == "surfacevel=model.geom_surfacevel":
                        allowed.update(ast.walk(op))
            for op in ast.walk(fn):
                if (
                    fn.name == "integrate"
                    and isinstance(op, (ast.Assign, ast.Expr))
                    and ast.unparse(op)
                    in {
                        "a['speed'][j] = model.geom_surfacevel[receivers, 0]",
                        "data = mj.MjData(model)",
                        "model.flg_surfacevel = 1",
                        "data.ctrl[:] = z['ctrl'][k]",
                        "model.geom_surfacevel[feed, 0] = z['feed'][k]",
                        "model.geom_surfacevel[receivers, 0] = z['speed'][k]",
                        "mj.mj_step(model, data)",
                    }
                ):
                    allowed.update(ast.walk(op))
            for op in ast.walk(fn):
                if (
                    op not in allowed
                    and isinstance(op, ast.Attribute)
                    and op.attr
                    in {
                        "flg_surfacevel",
                        "geom_surfacevel",
                        "ctrl",
                        "mj_step",
                        "mj_step1",
                        "mj_step2",
                        "MjData",
                        "mj_forward",
                        "mj_setState",
                        "step",
                        "Renderer",
                        "trigger",
                        "save",
                        "savez",
                        "savez_compressed",
                        "write_bytes",
                        "write_text",
                        "unlink",
                        "rename",
                        "open",
                        "mkdir",
                    }
                ):
                    v.hit(op, "B2", "only recorded commands in the independent three-pair integration")
        if v.path == ROUND_PLAN:
            if fn.name == "gaps" and [ast.unparse(a) for a in fn.body[:3]] != [
                "data = m.MjData(model)",
                "data.qpos[:] = joints",
                "m.mj_fwdPosition(model, data)",
            ]:
                v.hit(fn, "B2", "drum gaps require a fresh empty fixture state")
            for op in ast.walk(fn):
                if (
                    isinstance(op, ast.Attribute)
                    and op.attr in {"MjData", "mj_fwdPosition", "qpos"}
                    and not (fn.name == "gaps" and any(op in ast.walk(stmt) for stmt in fn.body[:3]))
                ):
                    v.hit(op, "B2", "one private static pose only")
                if (
                    isinstance(op, ast.Call)
                    and _attr(op.func) in {"fixture", "gaps"}
                    and (
                        fn.name != "evaluate"
                        or ast.unparse(op)
                        not in {
                            "path.fixture(0.64)",
                            "gaps(model, [0.0] * 9 + [*q, w, -w], center, pose[2], w, pose[1])",
                        }
                    )
                ):
                    v.hit(op, "B2", "stock empty fixture only")
                if isinstance(op, ast.Attribute) and op.attr in {
                    "step",
                    "mj_step",
                    "run",
                    "trigger",
                    "ctrl",
                    "Renderer",
                    "save",
                    "write_text",
                    "write_bytes",
                }:
                    v.hit(op, "B2", "static drum geometry only")
        if v.path in {H06_RUN, H07_RUN, H08_RUN}:
            allowed = set()
            for op in ast.walk(fn):
                if (
                    v.path == H07_RUN
                    and isinstance(op, (ast.Assign, ast.Return))
                    and (fn.name, ast.unparse(op))
                    in {
                        ("__init__", "self.gate = control.Commands(phases, rows)"),
                        ("next_command", "return self.gate.next_command(self.delivered, self.emergency)"),
                    }
                ):
                    allowed.update(ast.walk(op))
                if fn.name != "run":
                    continue
                if isinstance(op, (ast.Assign, ast.Expr)) and ast.unparse(op) in {
                    "program = plant.Commands('normal')"
                    if v.path == H06_RUN
                    else "program = Delivery(case, *plant.plan())"
                    if v.path == H07_RUN
                    else "program = prior.Delivery('normal', phases, profile.plan(rows))",
                    "packet = None",
                    "index, command = program.next_command(packet)",
                    "data.ctrl[:] = command",
                    "m.mj_step(model, data)",
                    "packet = reader.read(step, data.sensordata)",
                    "log['sensordata'][step] = data.sensordata",
                    "log['xpos'][step] = data.xpos[ids]",
                    "log['xquat'][step] = data.xquat[ids]",
                    "log[key][step] = getattr(data, key)",
                    "log = {k: np.empty((count, *getattr(data, k).shape)) for k in "
                    "('qpos', 'qvel', 'qacc_warmstart', 'actuator_force')}",
                }:
                    allowed.update(ast.walk(op))
                if isinstance(op, ast.For) and ast.unparse(op.iter) == "enumerate(data.contact)":
                    allowed.update(ast.walk(op.iter))
                if isinstance(op, ast.Call) and ast.unparse(op.func) == "trace.update":
                    for field in op.keywords:
                        if ast.unparse(field) in {
                            "final_qpos=data.qpos",
                            "final_qvel=data.qvel",
                            "final_qacc_warmstart=data.qacc_warmstart",
                        }:
                            allowed.update(ast.walk(field))
            for op in ast.walk(fn):
                if op in allowed:
                    continue
                if v.path == H08_RUN and isinstance(op, ast.Attribute) and op.attr in {"Delivery", "run"}:
                    v.hit(op, "B1", "H08 is restricted to the registered normal delivery")
                if isinstance(op, ast.Attribute) and op.attr in TRUTH | {
                    "ctrl",
                    "mj_step",
                    "mj_step1",
                    "mj_step2",
                    "step",
                    "trigger",
                    "Commands",
                    "next_command",
                    "geom_surfacevel",
                    "flg_surfacevel",
                }:
                    v.hit(op, "B1", "handover feedback only through the preceding sensor packet")
                if (
                    isinstance(op, ast.Name)
                    and isinstance(op.ctx, ast.Store)
                    and op.id in {"packet", "command", "program"}
                ):
                    v.hit(op, "B1", "no alternate feedback source")
                if (
                    isinstance(op, ast.Call)
                    and _attr(op.func) == "getattr"
                    and ast.unparse(op) != "getattr(model, key)"
                ):
                    v.hit(op, "B1", "only registered trace fields")
        if v.path in {P01_CAPTURE, P03_CAPTURE, P04_CAPTURE}:
            approved = set()
            for op in ast.walk(fn):
                if (
                    fn.name == "run"
                    and isinstance(op, ast.Assign)
                    and ast.unparse(op)
                    in {
                        "command = np.r_[nero_integrated.home(nero_integrated.press.Arm()), 0.0]",
                        "station.data.ctrl[:] = command",
                        "reply = feed_transfer_trial.advance(station, gate)",
                    }
                ):
                    approved.update(ast.walk(op))
                if (
                    fn.name == "run"
                    and isinstance(op, ast.For)
                    and ast.unparse(op.iter) == "(d.qpos, d.qvel, d.ctrl, d.qacc_warmstart, d.sensordata)"
                    and len(op.body) == 1
                    and ast.unparse(op.body[0]) == "states.update(a.tobytes())"
                ):
                    approved.update(ast.walk(op))
                if (
                    fn.name == "frame"
                    and isinstance(op, ast.Assign)
                    and ast.unparse(op) == "shot = station.trigger(name, width, height)"
                ):
                    approved.update(ast.walk(op))
                if (
                    fn.name == "run"
                    and isinstance(op, ast.keyword)
                    and ast.unparse(op) in {"center=body.xpos.tolist()", "rotation=body.xmat.tolist()"}
                ):
                    approved.update(ast.walk(op))
                if (
                    v.path in {P03_CAPTURE, P04_CAPTURE}
                    and fn.name == "run"
                    and isinstance(op, ast.Expr)
                    and ast.unparse(op)
                    == "evidence.append(clearance(model.geom_aabb, d.geom_xpos, d.geom_xmat, i in SCREENS))"
                ):
                    approved.update(ast.walk(op))
            for op in ast.walk(fn):
                if op not in approved and (
                    isinstance(op, ast.Attribute)
                    and op.attr
                    in TRUTH | {"ctrl", "step", "advance", "trigger", "command", "belt", "mj_step", "geom_surfacevel"}
                    or isinstance(op, ast.Name)
                    and op.id == "command"
                ):
                    v.hit(op, "B1", "only fixed home and recorded camera observations")
        if v.path in {SLOPE_RUN, FAN_RUN}:
            allowed = set()
            if v.path == SLOPE_RUN and fn.name == "build":
                for op in ast.walk(fn):
                    if (
                        isinstance(op, ast.Expr)
                        and ast.unparse(op) == "np.testing.assert_array_equal(getattr(model, attr), getattr(ref, attr))"
                    ):
                        allowed.update(ast.walk(op))
            for op in ast.walk(fn):
                if (
                    v.path == SLOPE_RUN
                    and fn.name == "build"
                    and isinstance(op, ast.Assign)
                    and ast.unparse(op)
                    in {"model.flg_surfacevel = 1", "spec.body('feed_000').pos = [1.12, -0.6, 0.0302]"}
                ):
                    allowed.update(ast.walk(op))
                if (
                    fn.name == "run"
                    and isinstance(op, (ast.Assign, ast.Expr, ast.keyword))
                    and ast.unparse(op)
                    in {
                        "arm = planner.home(planner.press.Arm())",
                        "data.ctrl[:] = np.r_[arm, 0.0]",
                        "model.geom_surfacevel[receivers, 0] = watch.speed",
                        "log['speed'].append(model.geom_surfacevel[receivers, 0].copy())",
                        "station.step()",
                        "enc = data.sensordata.copy()",
                        "watch.update(k, enc, ranges)",
                        "final_qpos=data.qpos",
                        "final_qvel=data.qvel",
                        "final_ctrl=data.ctrl",
                        "final_qacc_warmstart=data.qacc_warmstart",
                        "log[key].append(getattr(data, key).copy())",
                    }
                ):
                    allowed.update(ast.walk(op))
            fan_public = set()
            if v.path == FAN_RUN:
                for call in ast.walk(fn):
                    if isinstance(call, ast.Call) and (fn.name, ast.unparse(call)) in {
                        ("survey", "m.mj_ray(model, data, point, ray, None, True, -1, None)"),
                        ("update", "self.latch.observe(k - slope.START, enc[35], ranges)"),
                        ("run", "fixture.build('reference')"),
                        ("run", "samples.append((k, *survey(model, data, line, grid[1, :273], enc[0])))"),
                        ("run", "np.asarray([row[i] for row in samples])"),
                    }:
                        fan_public.update(ast.walk(call))
            for op in ast.walk(fn):
                if (
                    v.path == FAN_RUN
                    and op not in fan_public
                    and (
                        isinstance(op, ast.Attribute)
                        and op.attr in {"mj_ray", "observe", "classify", "build"}
                        or isinstance(op, ast.Name)
                        and op.id == "samples"
                        and isinstance(op.ctx, ast.Load)
                    )
                ):
                    v.hit(op, "B1", "only unfiltered measurement rays and public stop signals")
                if op not in allowed and (
                    isinstance(op, ast.Attribute)
                    and op.attr
                    in TRUTH
                    | {
                        "ctrl",
                        "qacc_warmstart",
                        "mj_step",
                        "step",
                        "trigger",
                        "command",
                        "geom_surfacevel",
                        "flg_surfacevel",
                    }
                    or isinstance(op, ast.Name)
                    and op.id in {"arm", "getattr"}
                ):
                    v.hit(op, "B1", "only public slope sensors and fixed home controls")
        if v.path == P04_CAPTURE:
            for op in ast.walk(fn):
                if isinstance(op, ast.Attribute) and op.attr == "znear" and isinstance(op.ctx, ast.Store):
                    if fn.name != "observe" or not any(
                        isinstance(stmt, ast.Assign)
                        and op in stmt.targets
                        and ast.unparse(stmt) == "station.model.vis.map.znear = 0.003"
                        for stmt in ast.walk(fn)
                    ):
                        v.hit(op, "B4", "only the registered narrow-camera near plane")
        if v.path in {ROUND_RUN, AXIAL_RUN}:
            allowed = set()
            for op in ast.walk(fn):
                if (
                    fn.name == "run"
                    and isinstance(op, (ast.Assign, ast.Expr, ast.keyword))
                    and ast.unparse(op)
                    in {
                        "receiver = model.geom('receive_C').id",
                        "data.ctrl[:] = command",
                        "model.geom_surfacevel[receiver, 0] = speed",
                        "receipt = feed_trial.advance(station, gate)",
                        "station.step()",
                        "frame = station.trigger('feed_top', 1280, 800)",
                        "log[key].append(getattr(data, key).copy())",
                        "final_qpos=data.qpos",
                        "final_qvel=data.qvel",
                        "final_ctrl=data.ctrl",
                        "final_qacc_warmstart=data.qacc_warmstart",
                    }
                ):
                    allowed.update(ast.walk(op))
            for op in ast.walk(fn):
                if op not in allowed and (
                    isinstance(op, ast.Attribute)
                    and op.attr
                    in TRUTH
                    | {
                        "ctrl",
                        "qacc_warmstart",
                        "mj_step",
                        "step",
                        "trigger",
                        "advance",
                        "geom_surfacevel",
                        "flg_surfacevel",
                    }
                    or isinstance(op, ast.Name)
                    and (
                        op.id == "receiver"
                        and isinstance(op.ctx, ast.Store)
                        or op.id == "getattr"
                        and fn.name != "build"
                    )
                ):
                    v.hit(op, "B1", "fixed receiver C and trace-only state")
        if v.path == BRAKE_RUN:
            allowed = set()
            for op in ast.walk(fn):
                if not isinstance(op, ast.Call):
                    continue
                if (fn.name, ast.unparse(op)) in {
                    ("tick", "super().tick(arm, position, lane, feed, speed)"),
                    ("stop", "self.tick(arm, position, lane, speed=value)"),
                    ("photo", "self.cell.trigger('feed_top', 1280, 800)"),
                    (
                        "finish",
                        "save('final.npz', dict(t=data.time, qpos=data.qpos, qvel=data.qvel, "
                        "ctrl=data.ctrl, qacc_warmstart=data.qacc_warmstart))",
                    ),
                }:
                    allowed.update(ast.walk(op))
            for op in ast.walk(fn):
                if (
                    op not in allowed
                    and isinstance(op, ast.Attribute)
                    and op.attr
                    in TRUTH
                    | {
                        "ctrl",
                        "tick",
                        "step",
                        "mj_step",
                        "trigger",
                        "geom_surfacevel",
                        "flg_surfacevel",
                        "qacc_warmstart",
                    }
                ):
                    v.hit(op, "B1", "braking uses the public load sensors and latched commands only")
        if v.path == STRIP_RUN:
            allowed = set()
            final = {
                k
                for call in ast.walk(fn)
                if isinstance(call, ast.Call) and ast.unparse(call.func) == "arrays.update"
                for k in call.keywords
            }
            for op in ast.walk(fn):
                if fn.name == "record" and (
                    op in final
                    and ast.unparse(op)
                    in {"final_qpos=data.qpos", "final_qvel=data.qvel", "final_qacc_warmstart=data.qacc_warmstart"}
                    or isinstance(op, ast.Expr)
                    and ast.unparse(op)
                    in {
                        "log['sensordata'].append(data.sensordata.copy())",
                        "log[key].append(getattr(data, key).copy())",
                    }
                ):
                    allowed.update(ast.walk(op))
            for op in ast.walk(fn):
                if op in allowed:
                    continue
                if isinstance(op, ast.Attribute) and op.attr in TRUTH | {
                    "sensordata",
                    "qpos",
                    "qvel",
                    "qacc_warmstart",
                }:
                    v.hit(op, "B1", "touch matrix state is evidence only")
                if isinstance(op, ast.Call) and ast.unparse(op.func) == "getattr":
                    v.hit(op, "B1", "only the fixed trace loop can extract state")
                if (
                    isinstance(op, ast.Attribute)
                    and op.attr
                    in {"belt", "command", "trigger", "step", "mj_step", "geom_surfacevel", "flg_surfacevel"}
                    and (fn.name != "record" or ast.unparse(op) != "station.step")
                ):
                    v.hit(op, "B2", "fixed touch matrix never drives belts")
                targets = (
                    op.targets
                    if isinstance(op, ast.Assign)
                    else [op.target]
                    if isinstance(op, (ast.AnnAssign, ast.AugAssign, ast.NamedExpr))
                    else []
                )
                if any(
                    (isinstance(a, ast.Attribute) and a.attr == "ctrl") or (isinstance(a, ast.Name) and a.id == "home")
                    for t in targets
                    for a in ast.walk(t)
                ):
                    if fn.name != "record" or ast.unparse(op) not in {
                        "home = np.r_[planner.home(planner.press.Arm()), 0.0]",
                        "data.ctrl[:] = home",
                    }:
                        v.hit(op, "B4", "only fixed home compensation")
        if v.path == STRIP_BUILD:
            for op in ast.walk(fn):
                if isinstance(op, ast.Attribute) and (
                    op.attr
                    in {"MjData", "step", "command", "ctrl", "trigger", "geom_surfacevel", "run", "Cell", "Renderer"}
                    or op.attr.startswith("mj_")
                ):
                    v.hit(op, "B2", "touch zone comparison is compilation only")
        if v.path in {ROLL_QUERY, ROLL_BRANCH}:
            allowed = set()
            if fn.name == ("position" if v.path == ROLL_QUERY else "query"):
                for op in ast.walk(fn):
                    if isinstance(op, (ast.Expr, ast.Assign)) and ast.unparse(op) in {
                        "m.mj_fwdPosition(model, data)",
                        "data = m.MjData(model)",
                    }:
                        allowed.update(ast.walk(op))
            for op in ast.walk(fn):
                if (
                    isinstance(op, ast.Attribute)
                    and op not in allowed
                    and (
                        op.attr.startswith("mj_")
                        or op.attr in {"MjData", "Renderer", "step", "ctrl", "trigger", "run", "geom_surfacevel"}
                    )
                ):
                    v.hit(op, "B2", "static garment position probe only")
        if v.path == STATIC_QUERY:
            for item in ast.walk(fn):
                if (
                    isinstance(item, ast.Attribute)
                    and item.attr.startswith("mj_")
                    and (item.attr != "mj_fwdPosition" or fn.name != "query")
                ):
                    v.hit(item, "B2", "only static position queries")
        if v.path in {JOIN_RUN, JOIN_TEST, PRINT_RUN, PRINT_CASE, DOCK_RUN}:
            for op in ast.walk(fn):
                if isinstance(op, ast.Assign):
                    targets = op.targets
                elif isinstance(op, (ast.AnnAssign, ast.AugAssign, ast.NamedExpr)):
                    targets = [op.target]
                else:
                    targets = []
                if any(
                    isinstance(a, ast.Attribute)
                    and a.attr
                    in {
                        "ctrl",
                        "geom_surfacevel",
                        "flg_surfacevel",
                        "pos",
                        "quat",
                        "qpos0",
                        "actuator_trnid",
                        "uservert",
                        "dof_length",
                    }
                    for target in targets
                    for a in ast.walk(target)
                ):
                    if (
                        v.path == PRINT_RUN
                        and fn.name == "build"
                        and ast.unparse(op) == "mesh.uservert = vertices.ravel()"
                    ):
                        continue
                    if v.path == DOCK_RUN and (fn.name, ast.unparse(op)) in {
                        ("build", "parcel.pos = [6.7, 0, 0.0302]"),
                        ("run", "model.flg_surfacevel = 1"),
                        ("run", "data.ctrl[:] = np.r_[arm, position]"),
                        ("run", "model.geom_surfacevel[receivers, 0] = speed"),
                    }:
                        continue
                    if v.path not in {JOIN_RUN, PRINT_RUN} or (fn.name, ast.unparse(op)) not in {
                        ("run", "data.ctrl[:] = command"),
                        ("run", "model.geom_surfacevel[receivers, 0] = speeds"),
                        ("build", "parcel.pos = np.fromstring(source.get('pos'), sep=' ')"),
                        ("build", "parcel.quat = np.fromstring(source.get('quat'), sep=' ')"),
                    }:
                        v.hit(op, "B4", "only feed initialization, stock control and receiver speed are permitted")
                if isinstance(op, ast.Call) and _attr(op.func) in {
                    "command",
                    "mj_step",
                    "mj_step1",
                    "mj_step2",
                    "belt",
                    "run",
                    "integrate",
                }:
                    v.hit(op, "B2", "the continuous cell reuses only the original arrival and station step")
        if v.path == RACK:
            for op in ast.walk(fn):
                if (
                    isinstance(op, ast.Attribute)
                    and op.attr in TRUTH | PRIVATE_FIELDS
                    and fn.name in {"observation", "controls", "curtain", "inhibit", "permit", "request", "program"}
                ):
                    v.hit(op, "B1", "rack interlocks only use encoder and unfiltered beam observations")
                if isinstance(op, ast.Assign) and any(
                    isinstance(a, ast.Attribute) and a.attr in {"ctrl", "flg_surfacevel", "geom_surfacevel"}
                    for t in op.targets
                    for a in ast.walk(t)
                ):
                    if fn.name != "run" or ast.unparse(op) not in {
                        "data.ctrl[:] = command",
                        "model.flg_surfacevel = 1",
                        "model.geom_surfacevel[receivers, 0] = speeds",
                    }:
                        v.hit(op, "B4", "unreviewed rack drive")
        if v.path in {TRANSFER, HANDOVER_RUN, H04, H05_RUN}:
            for op in ast.walk(fn):
                if isinstance(op, ast.Assign):
                    for target in op.targets:
                        if any(
                            isinstance(a, ast.Attribute) and a.attr in {"ctrl", "geom_surfacevel", "flg_surfacevel"}
                            for a in ast.walk(target)
                        ):
                            if v.path in {HANDOVER_RUN, H04, H05_RUN} and ast.unparse(op) != "data.ctrl[:] = command":
                                v.hit(op, "B4", "handover uses native controls only")
                            if fn.name != "run" or ast.unparse(op) not in {
                                "data.ctrl[:] = command",
                                "model.flg_surfacevel = 1",
                                "model.geom_surfacevel[receiver, 0] = speed",
                            }:
                                v.hit(
                                    op, "B4", "only preplanned native commands and receiver surface speed are permitted"
                                )
                if (
                    isinstance(op, ast.Attribute)
                    and op.attr in TRUTH | PRIVATE_FIELDS
                    and fn.name in {"plan", "program"}
                ):
                    v.hit(op, "B1", "trajectory planning must not observe the parcel")
        if (v.path, fn.name) in {(P03, "ranges"), (INLET_RUN, "sample")}:
            rays = [ast.unparse(op) for op in ast.walk(fn) if isinstance(op, ast.Call) and _attr(op.func) == "mj_ray"]
            if rays != ["m.mj_ray(model, data, start, ray, None, True, -1, None)"]:
                v.hit(fn, "B1", "all groups and bodies must occlude the beam, with no identity output")
            for op in ast.walk(fn):
                if isinstance(op, ast.Attribute) and op.attr in TRUTH | PRIVATE_FIELDS:
                    v.hit(op, "B1", "layered distances cannot use private state")
        if v.path == PB_LIVE:
            for op in ast.walk(fn):
                if not isinstance(op, ast.Call):
                    continue
                if _attr(op.func) in {"mju_threadpool", "set_mjcb_time", "mj_step"} and (
                    fn.name != "probe"
                    or ast.unparse(op)
                    not in {
                        "m.mju_threadpool(data, 4)",
                        "m.set_mjcb_time(time.perf_counter)",
                        "m.set_mjcb_time(None)",
                        "m.mj_step(model, data)",
                    }
                ):
                    v.hit(op, "B4", "PB timer and thread count are fixed for the isolated comparison")
        if v.path == SHOT:
            for op in ast.walk(fn):
                if isinstance(op, ast.Attribute) and op.attr in TRUTH | PRIVATE_FIELDS and fn.name != "reference":
                    v.hit(op, "B1", "only sealed scoring may read final poses")
                if (
                    isinstance(op, ast.Call)
                    and _attr(op.func) in {"command", "update", "belt"}
                    and (
                        fn.name != "integrate" or ast.unparse(op) not in {"gate.update(distances)", "station.belt(0.0)"}
                    )
                ):
                    v.hit(op, "B1", "frozen arrival trial can only stop from opposed distances")
        if v.path == PRESS:
            for op in ast.walk(fn):
                if isinstance(op, ast.Attribute) and op.attr in TRUTH | PRIVATE_FIELDS:
                    if fn.name not in {"run", "pose"}:
                        v.hit(op, "B1", "press plan cannot see the live trial")
                if isinstance(op, ast.Assign) and any(ast.unparse(t).startswith("data.ctrl") for t in op.targets):
                    if fn.name != "run" or ast.unparse(op) != "data.ctrl[:] = command":
                        v.hit(op, "B2", "press accepts only precomputed commands")
                if (
                    isinstance(op, ast.For)
                    and ast.unparse(op.target) == "(step, command)"
                    and (ast.unparse(op.iter) != "enumerate(planned['ctrl'])")
                ):
                    v.hit(op, "B1", "press must use the fixed plan")
        if v.path in {REINTEGRATE, PRESS_VERIFY, PICK_VERIFY, TRANSFER_VERIFY, UNDER, H03_CAPTURE, HANDOVER_VERIFY}:
            if v.path == TRANSFER_VERIFY:
                for node in ast.walk(fn):
                    if (
                        isinstance(node, ast.Attribute)
                        and isinstance(node.ctx, ast.Store)
                        and node.attr == "flg_surfacevel"
                    ):
                        if fn.name != "integrate" or not any(
                            isinstance(a, ast.Assign) and node in a.targets and ast.unparse(a) == "m.flg_surfacevel = 1"
                            for a in fn.body
                        ):
                            v.hit(node, "B2", "receiver speed must be enabled at integration setup")
                    if isinstance(node, ast.Assign) and any(ast.unparse(t) == "belt" for t in node.targets):
                        if ast.unparse(node) != "belt = m.geom('receive_C').id":
                            v.hit(node, "B2", "only the named receiving belt may move")
            for op in ast.walk(fn):
                if isinstance(op, ast.Assign) and any("ctrl" in ast.unparse(t) for t in op.targets):
                    if fn.name != "integrate" or ast.unparse(op) != "d.ctrl[:] = z['ctrl'][k]":
                        v.hit(op, "B2", "verification accepts only the recorded command row")
                if isinstance(op, ast.Attribute) and op.attr in {"mj_step", "MjData"} and fn.name != "integrate":
                    v.hit(op, "B2", "one independent integration loop only")
                if isinstance(op, ast.Assign) and any("geom_surfacevel" in ast.unparse(t) for t in op.targets):
                    if (
                        v.path not in {PRESS_VERIFY, PICK_VERIFY, TRANSFER_VERIFY}
                        or fn.name != "integrate"
                        or ast.unparse(op) != "m.geom_surfacevel[belt, 0] = z['speed'][k]"
                    ):
                        v.hit(op, "B2", "only the recorded moving belt speed is permitted")
        for node in ast.walk(fn):
            if isinstance(node, ast.Assign) and v.path == ARM:
                for t in node.targets:
                    if isinstance(t, (ast.Attribute, ast.Subscript)) and ast.unparse(t) not in {
                        "self.model",
                        "self.data",
                        "self.joints",
                        "self.drives",
                        "self.arm",
                        "self.shots",
                        "self.scratch",
                        "self.scratch.qpos[:7]",
                        "self.data.ctrl[ids]",
                        "self.model.flg_surfacevel",
                        "self.model.geom_surfacevel[self.model.geom('feed_belt').id, 0]",
                    }:
                        v.hit(node, "B4", "unreviewed assembly or plant mutation")
                    if ast.unparse(t) == "self.scratch" and ast.unparse(node.value) != "m.MjData(self.arm)":
                        v.hit(node, "B2", "gravity requires a private single-arm state")
            if not isinstance(node, ast.Call):
                continue
            if (
                v.path == INLET_RUN
                and _attr(node.func) in {"command", "step", "belt", "update", "mj_step"}
                and (
                    fn.name != "advance"
                    or ast.unparse(node) not in {"gate.update(distances)", "station.belt(gate.speed)", "station.step()"}
                )
            ):
                v.hit(node, "B1", "drive only from the curtain gate")
            if (
                v.path == ARRIVAL
                and _attr(node.func) in {"command", "update", "belt"}
                and ast.unparse(node) not in {"gate.update(distances)", "station.belt(0.0)"}
                and not (fn.name == "advance" and ast.unparse(node) == "station.belt(gate.speed)")
            ):
                v.hit(node, "B1", "arrival can only stop the belt from range observations")
            if (
                isinstance(node.func, ast.Name)
                and node.func.id == "setattr"
                and (v.path != ARM or ast.unparse(node) != "setattr(spec.option, name, getattr(arm.option, name))")
            ):
                v.hit(node, "B4", "unreviewed model override")
        if v.path in {SENSE, INLET} and fn.name == "update" and ast.unparse(fn.args) != "self, distances":
            v.hit(fn, "B1", "only opposed distances may reach the stop gate")
        for n in ast.walk(fn):
            if isinstance(n, ast.Assign) and ast.unparse(n) in writes:
                exceptions.add(n.lineno)

            if isinstance(n, ast.Attribute):
                if n is not rack_drive and n.attr in {
                    "add_actuator",
                    "add_equality",
                    "add_exclude",
                    "mj_applyFT",
                    "mj_resetData",
                }:
                    v.hit(n, "B2", "no auxiliary actuator, constraint, force or reset")
                if v.path == CAMERA and n.attr in {"command", "step", "mj_step", "belt"} | TRUTH:
                    v.hit(n, "B2", "static camera fixtures cannot drive the plant")
                if v.path == ARRIVAL and fn.name == "sample" and n.attr in TRUTH | PRIVATE_FIELDS:
                    v.hit(n, "B1", "range samples may not read ground truth")
                if v.path in {
                    ARM_TEST,
                    PRESS_TEST,
                    HANDOVER,
                    HANDOVER_TEST,
                    OUTFEED,
                    OUTFEED_TEST,
                    SOFT,
                    RACK_TEST,
                    JOIN_TEST,
                    PRINT_CASE,
                    H04_CASE,
                } and n.attr in {
                    "step",
                    "mj_step",
                    "trigger",
                    "Renderer",
                }:
                    v.hit(n, "B2", "assembly tests must not run physics or rendering")
                if n.attr in TRUTH | PRIVATE_FIELDS and (
                    v.path == ARM and fn.name not in {"gravity", "encoders"} or v.path == TRIAL and fn.name != "run"
                ):
                    v.hit(n, "B1", "NERO commands cannot read parcel or simulator truth")
            if isinstance(n, ast.Call) and _attr(n.func) == "command":
                if v.path in {TRIAL, PICK_RUN, P03} and ast.unparse(n) != "station.command(side, q, opening)":
                    v.hit(n, "B1", "the recorder cannot feed commands back into the trial")
                if v.path == STATION and (
                    fn.name != "step" or ast.unparse(n) != "self.station.command(side, q, opening)"
                ):
                    v.hit(n, "B1", "only the paced station may issue a reviewed command")
            if (
                v.path in {SCAN_CAM, PAPER}
                and isinstance(n, ast.Attribute)
                and n.attr in {"mj_step", "command", "step", "belt"}
            ):
                v.hit(n, "B2", "static print comparisons cannot move the plant")
    return exceptions


def preview_checks(v, tree):
    """The preview reads archived public bytes. Its test must never start a listener."""
    allowed_os = {
        "os.open(ROOT, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)",
        "os.open(part, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK, dir_fd=fd)",
        "os.read(fd, info.st_size)",
        "os.fstat(fd)",
        "os.close(fd)",
        "os.listdir(fd)",
    }
    parents = {child: node for node in ast.walk(tree) for child in ast.iter_child_nodes(node)}
    for node, parent in parents.items():
        if isinstance(node, (ast.Import, ast.ImportFrom)):
            for alias in node.names:
                root = (getattr(node, "module", None) or alias.name).split(".")[0]
                if root in {"http", "os"} and ast.unparse(node) not in {
                    "import os",
                    "from http.server import BaseHTTPRequestHandler, HTTPServer",
                }:
                    v.hit(node, "D2", "preview only uses the fixed HTTP handler and read-only descriptors")
        if isinstance(node, ast.Name) and node.id == "os":
            if isinstance(parent, ast.Attribute) and parent.attr.startswith("O_") and isinstance(parent.ctx, ast.Load):
                continue
            call = parents.get(parent)
            if not isinstance(call, ast.Call) or call.func is not parent or ast.unparse(call) not in allowed_os:
                v.hit(node, "D2", "preview requires read-only no-follow descriptors")
        if isinstance(node, ast.Name) and node.id == "HTTPServer":
            if (
                v.path != PREVIEW
                or not isinstance(parent, ast.Call)
                or ast.unparse(parent) != "HTTPServer(('127.0.0.1', 18762), Handler)"
            ):
                v.hit(node, "D2", "preview requires the dedicated loopback endpoint")
        if isinstance(node, ast.Call):
            name = ast.unparse(node.func).split(".")[-1]
            if name in {
                "write_bytes",
                "write_text",
                "unlink",
                "rename",
                "mkdir",
                "rmdir",
                "touch",
                "chmod",
                "symlink_to",
                "hardlink_to",
                "extract",
                "extractall",
                "read_bytes",
                "read_text",
                "exec",
                "eval",
                "__import__",
            } or (name == "open" and ast.unparse(node.func) != "os.open"):
                v.hit(node, "D2", "preview reads only through reviewed file descriptors")
            if v.path == PREVIEW_TEST and name in {"main", "serve_forever", "serve", "HTTPServer"}:
                v.hit(node, "D2", "preview tests cannot start a server")


def check_source(path, src):
    """Return sorted (line, rule, message) violations for one repo-relative file."""
    path = posixpath.normpath(path.replace("\\", "/"))  # Windows callers may pass sim\\runtime.py
    if path.startswith(("sim/nero", "sim/test_nero")) and path.endswith(".py") and path not in OFFLINE_IMPORTS:
        return [(1, "D2", "register each NERO station entry and its dependencies before use")]
    if path.endswith(".xml"):
        return [
            (i, "B2", "MJCF equality constraint")
            for i, line in enumerate(src.splitlines(), 1)
            if re.search(r"<\s*(connect|" + B2_WORD.pattern + ")", line)
        ]
    tree = ast.parse(src, path)
    v = Visitor(path, tree)
    v.visit(tree)
    if path in {PREVIEW, PREVIEW_TEST}:
        preview_checks(v, tree)
    if path in {
        H06,
        H06_STATIC,
        H06_TEST,
        H06_PREFIX,
        H07_RECORD_TEST,
        H08_RUN_TEST,
        H07,
        H07_CASE,
        PARALLAX,
        PARALLAX_TEST,
        H08,
        H08_TEST,
        ROLL_BRANCH_TEST,
        CAPSULE_CASE,
        IMPULSE_TEST,
        THREE_VERIFY_TEST,
        BINDING,
        BINDING_TEST,
        ROUND_PLAN_TEST,
        OUTLINE,
        OUTLINE_TEST,
        OFFSET_MOUNT,
        ROUND_MOTION_TEST,
        ROUND_MOTION,
        P02_MOUNT,
        P02_TEST,
        P02_READ,
        PRIVATE_FIXTURE,
        PRIVATE_CASE,
    }:
        forbidden = TRUTH | {"MjData", "ctrl", "step", "trigger", "run", "Renderer", "geom_surfacevel"}
        for item in ast.walk(tree):
            if isinstance(item, ast.Attribute) and (item.attr in forbidden or item.attr.startswith("mj_")):
                v.hit(item, "B1", "static assembly and synthetic sensor packets only")
    if path in {BINDING, BINDING_TEST}:
        allowed = set()
        if path == BINDING:
            for fn in ast.walk(tree):
                if isinstance(fn, ast.FunctionDef) and fn.name == "complete":
                    for op in fn.body:
                        if isinstance(op, ast.Assign) and ast.unparse(op) == (
                            "raw, physical = replay.project(folder, pins, model, home, 0, "
                            "self.key, self.manifest, self.originals)"
                        ):
                            allowed.update(ast.walk(op))
        for op in ast.walk(tree):
            if isinstance(op, ast.Attribute) and op not in allowed and op.attr in {"project", "integrate"}:
                v.hit(op, "D2", "only the sealed batch completion may request projection")
    if path == AXIAL_RUN:
        permitted = {"original.build()", "motion.observe(frame, k, receipt, distances[-26:])", "parallel.checked(pose)"}
        for op in ast.walk(tree):
            if (
                isinstance(op, ast.Call)
                and _attr(op.func) in {"build", "observe", "checked", "plan", "run"}
                and ast.unparse(op) not in permitted
            ):
                v.hit(op, "B1", "only the original fixture and public checked plan")
    if path == YAW_PLAN:
        for item in ast.walk(tree):
            if (
                isinstance(item, ast.Attribute)
                and ast.unparse(item.value) in {"drum", "drum.path"}
                and ast.unparse(item)
                not in {"drum.path", "drum.path.fixture", "drum.WEIGHT", "drum.footprint", "drum.gaps"}
            ):
                v.hit(item, "B1", "only static geometry and empty-arm clearance")
    if path == YAW_DRIFT:
        for item in ast.walk(tree):
            if isinstance(item, ast.FunctionDef) and item.name == "observed":
                for sub in ast.walk(item):
                    if (
                        isinstance(sub, ast.Subscript)
                        and isinstance(sub.value, ast.Name)
                        and sub.value.id == "trace"
                        and ast.unparse(sub) != "trace['distances']"
                    ):
                        v.hit(sub, "B1", "only the public curtain may enter the yaw estimate")
            if (
                isinstance(item, ast.Call)
                and ast.unparse(item.func).startswith(("yaw.", "motion."))
                and ast.unparse(item)
                not in {
                    "yaw.compare(public)",
                    "yaw.centering(public)",
                    "yaw.clearance(public)",
                    "motion.observe(frame, int(frame['geometry_step']), receipt, trace['distances'][-26:])",
                }
            ):
                v.hit(item, "B1", "only public drum observations reach the planner")
    if path in {BINDING, BOUND_STATION, MJB_READ, MJB_PIPE, MJB_CHILD}:
        for op in ast.walk(tree):
            direct = isinstance(op, ast.Attribute) and op.attr == "signature" and not isinstance(op.ctx, ast.Load)
            indirect = (
                isinstance(op, ast.Call)
                and ast.unparse(op.func).split(".")[-1] in {"setattr", "delattr", "__setattr__", "__delattr__"}
                and any(isinstance(arg, ast.Constant) and arg.value == "signature" for arg in op.args)
            )
            if direct or indirect:
                v.hit(op, "B2", "preserve the original compilation signature")
    if path in {MJB_READ, MJB_CASE, MJB_PIPE, MJB_CHILD, MJB_PIPE_CASE}:
        allowed_wire = {
            MJB_READ: {"m.MjModel.from_binary_path('single.mjb', assets={'single.mjb': blob})"},
            MJB_PIPE: {
                "nero_printed_trial.build(0)",
                "m.mj_saveModel(model, buffer=buf)",
                "subprocess.Popen([str(PYTHON), '-IB', str(CHILD), str(proof)], stdin=subprocess.PIPE, "
                "stdout=writer, stderr=subprocess.DEVNULL, pass_fds=(proof,), close_fds=True, env=ENV, "
                "cwd=ROOT, start_new_session=True)",
            },
        }
        for op in ast.walk(tree):
            if isinstance(op, ast.Call):
                name = ast.unparse(op.func).split(".")[-1]
                if name in {
                    "Popen",
                    "run",
                    "system",
                    "popen",
                    "spawn",
                    "open",
                    "read_bytes",
                    "write_bytes",
                    "from_binary_path",
                    "mj_saveModel",
                    "from_xml_path",
                    "from_xml_string",
                    "build",
                    "advance",
                    "launch",
                    "Pending",
                    "gateway",
                    "mj_step",
                    "step",
                    "trigger",
                    "Renderer",
                    "drive",
                    "integrate",
                    "project",
                    "check_output",
                    "check_call",
                } and ast.unparse(op) not in allowed_wire.get(path, set()):
                    v.hit(op, "D2", "only the public static model and fixed anonymous pipe are permitted")
                if (
                    path == MJB_PIPE_CASE
                    and name == "transfer"
                    and ast.unparse(op) != "pipe.transfer(b'altered', bytes(32))"
                ):
                    v.hit(op, "D2", "synthetic precommit rejection only")
    if path in {BOUND_STATION, BOUND_CASE}:
        launches = set()
        if path == BOUND_STATION:
            for method in ast.walk(tree):
                if not isinstance(method, ast.FunctionDef) or method.name != "run":
                    continue
                for block in method.body:
                    if (
                        isinstance(block, ast.Try)
                        and ast.unparse(block.body[0])
                        == ("fields = self._binding.consume(trial.gateway, reply, trial.op.stamp())")
                        and ast.unparse(block.body[-1]) == "return j02_cell.launch(trial, 'interact', assets, port_fd)"
                    ):
                        launches.add(block.body[-1].value)
        for item in ast.walk(tree):
            if isinstance(item, ast.Attribute) and item.attr in TRUTH | {
                "ctrl",
                "geom_surfacevel",
                "trigger",
                "mj_step",
                "build",
                "gateway_server",
            }:
                v.hit(item, "B1", "bound station inherits acquisition without fixture access")
            if (
                isinstance(item, ast.Call)
                and _attr(item.func) in {"launch", "gateway", "drive", "system", "Popen", "start", "listen"}
                and item not in launches
            ):
                v.hit(item, "D2", "launch only after one-shot release consumption")
            if (
                path == BOUND_CASE
                and isinstance(item, ast.Call)
                and _attr(item.func) in {"advance", "run", "seal", "umask"}
            ):
                v.hit(item, "D2", "in-memory binding tests only")
    if path == SCRIPT_INTENT:
        for op in ast.walk(tree):
            if isinstance(op, ast.keyword) and (
                op.arg == "click" or (op.arg == "source" and ast.unparse(op.value) != "'script'")
            ):
                v.hit(op, "B1", "script intent cannot impersonate a click or user")
            if isinstance(op, ast.Dict):
                for k, val in zip(op.keys, op.values, strict=True):
                    if isinstance(k, ast.Constant) and (
                        k.value == "click" or k.value == "source" and ast.unparse(val) != "'script'"
                    ):
                        v.hit(k, "B1", "script-only intent provenance")
    if path == ROUND_MOTION:
        for op in ast.walk(tree):
            if (
                isinstance(op, ast.Name)
                and op.id == "drum"
                and not any(
                    isinstance(a, ast.Attribute)
                    and a.value is op
                    and a.attr in {"estimate", "footprint", "route", "WEIGHT"}
                    for a in ast.walk(tree)
                )
            ):
                v.hit(op, "B1", "only public drum geometry and route")
    if path in {P03_SCORE, P03_TEST, P04_SCORE, P04_TEST}:
        for item in ast.walk(tree):
            if (
                isinstance(item, ast.Call)
                and _attr(item.func) == "open"
                and (path not in {P03_SCORE, P04_SCORE} or ast.unparse(item) != "(ROOT / 'audit.json').open('x')")
            ):
                v.hit(item, "D2", "only exclusive optical audit output")
            if (
                path in {P03_TEST, P04_TEST}
                and isinstance(item, ast.Attribute)
                and item.attr in {"run", "observe", "frame", "batch", "main", "audit", "trigger", "step", "assembly"}
            ):
                v.hit(item, "D2", "only synthetic optical checks")
    if path in {RECEIPT_LOG, RECEIPT_CASE}:
        permitted = {
            "os.open(name, READ, dir_fd=fd)",
            "os.open(name, CREATE, 384, dir_fd=fd)",
            "os.open(OUT, DIRECTORY)",
            "os.open(component, DIRECTORY, dir_fd=fd)",
            "os.open(self.commit, DIRECTORY, dir_fd=parent)",
            "os.mkdir(self.commit, 448, dir_fd=parent)",
        }
        for item in ast.walk(tree):
            if not isinstance(item, ast.Call):
                continue
            method = ast.unparse(item.func).split(".")[-1]
            if method in {"system", "popen", "fork", "spawn", "execv", "startfile"}:
                v.hit(item, "D2", "no witness subprocesses")
            if (
                path == RECEIPT_LOG
                and method
                in {"open", "mkdir", "write_bytes", "write_text", "unlink", "remove", "rename", "replace", "truncate"}
                and ast.unparse(item) not in permitted
            ):
                v.hit(item, "D2", "witness files use only reviewed descriptor-relative operations")
            if (
                path == RECEIPT_CASE
                and method == "TemporaryDirectory"
                and ast.unparse(item) != "tempfile.TemporaryDirectory(dir=w.OUT)"
            ):
                v.hit(item, "D2", "receipt fixtures stay under telemetry/out")
    if path == P02_READ:
        for item in ast.walk(tree):
            if (
                isinstance(item, ast.Call)
                and _attr(item.func)
                in {
                    "mkdir",
                    "open",
                    "read_bytes",
                    "read_text",
                    "write_bytes",
                    "write_text",
                    "load",
                    "save",
                    "rename",
                    "unlink",
                }
                and ast.unparse(item)
                not in {
                    "OUT.mkdir(parents=True)",
                    "output.open('x')",
                    "output.read_bytes()",
                    "path.read_bytes()",
                    "np.load(path, allow_pickle=False)",
                }
            ):
                v.hit(item, "D2", "only digest-bound public inputs and exclusive prediction output")
    if path in CELL_LIBS:
        if path in {
            FACE_AUDIT,
            FACE_CASE,
            STATIC_CASE,
            H_ANALYSIS,
            H_ANALYSIS_TEST,
            DOCK_SCORE,
            PAIR_SCORE,
            ISOLATED_SCORE,
            FAN_SCORE,
            FAN_TEST,
            SLOPE_SCORE,
            BRAKE_SCORE,
            YAW_DRIFT,
            AXIAL_AUDIT,
            P01_SCORE,
            P03_SCORE,
            P04_SCORE,
            STRIP_SCORE,
        }:
            for item in ast.walk(tree):
                if isinstance(item, ast.Attribute) and item.attr in {
                    "save",
                    "savez",
                    "savez_compressed",
                    "write_bytes",
                    "write_text",
                    "unlink",
                    "rename",
                    "step",
                    "trigger",
                    "run",
                    "command",
                    "integrate",
                }:
                    v.hit(item, "D2", "offline analysis cannot write or drive")
        if path in {JOIN_SCORE, PRINT_SCORE}:
            helpers = {"tr.digest", "tr.nero_trial", "tr.nero_trial.rotations", "tr.back", "tr.pad"}
            for node in ast.walk(tree):
                if (
                    isinstance(node, ast.ImportFrom)
                    and node.module
                    and node.module.split(".")[0] == "sim"
                    and ast.unparse(node) != "from sim import nero_transfer as tr"
                ):
                    v.hit(node, "D2", "fixed transfer helpers only")
                if isinstance(node, ast.Attribute):
                    name = ast.unparse(node)
                    if (name.startswith("tr.") and name not in helpers) or node.attr in {
                        "save",
                        "savez",
                        "savez_compressed",
                        "write_bytes",
                        "write_text",
                        "open",
                        "unlink",
                        "rename",
                        "replace",
                        "run",
                        "step",
                        "command",
                        "trigger",
                    }:
                        v.hit(node, "D2", "transfer diagnostics may only read the sealed trial")
        if path in {J02, J02_TEST, J02_STATION, J02_STATION_TEST, OPERATOR_TEST}:
            for item in ast.walk(tree):
                if isinstance(item, ast.Attribute) and item.attr in {
                    "serve_forever",
                    "handle_request",
                    "bind",
                    "listen",
                    "mj_step",
                    "ctrl",
                    "qpos",
                    "qvel",
                    "geom_surfacevel",
                    "Renderer",
                    "trigger",
                }:
                    v.hit(item, "D2", "no server or direct physical access in three-shot adapters")
                if (
                    path in {J02_TEST, J02_STATION_TEST, OPERATOR_TEST}
                    and isinstance(item, ast.Call)
                    and _attr(item.func) in {"gateway", "HTTPServer", "step", "tick_physics", "photo"}
                ):
                    v.hit(item, "D2", "only in-memory doubles")
        if path in {J_GATE, J_GATE_TEST, PRINT_PLAN}:
            for item in ast.walk(tree):
                if isinstance(item, ast.Attribute):
                    if (
                        (ast.unparse(item.value) == "nero_panel" and item.attr not in {"poll_sample", "valid_click"})
                        or (ast.unparse(item.value) == "planner" and item.attr != "plan")
                        or item.attr
                        in {
                            "serve_forever",
                            "handle_request",
                            "bind",
                            "listen",
                            "mj_step",
                            "qpos",
                            "qvel",
                            "ctrl",
                            "model",
                            "data",
                        }
                    ):
                        v.hit(item, "D2", "only public image helpers and in-memory transport")
                if (
                    isinstance(item, ast.ImportFrom)
                    and item.module
                    and item.module.split(".")[0] in {"sim", "cockpit", "perception", "http"}
                    and ast.unparse(item)
                    not in {
                        "from cockpit import nero_panel",
                        "from cockpit import j01_gateway",
                        "from sim import nero_integrated as planner",
                        "from perception import feed_read, top_read",
                        "from http.server import BaseHTTPRequestHandler, HTTPServer",
                    }
                ):
                    v.hit(item, "D2", "fixed public helper imports only")
        if path == JOIN_PLAN:
            limits = {
                a.value
                for a in ast.walk(tree)
                if isinstance(a, ast.Attribute) and ast.unparse(a) == "arm.model.actuator_ctrlrange"
            }
            for node in ast.walk(tree):
                if isinstance(node, (ast.Import, ast.ImportFrom)) and ast.unparse(node) not in {
                    "import numpy as np",
                    "from perception import feed_read, top_read",
                    "from sim import nero_press as press",
                }:
                    v.hit(node, "D2", "only public transfer vision and the private stock arm are available")
                if isinstance(node, ast.Attribute) and (
                    (
                        node.attr in {"model", "data", "Station", "run", "step", "trigger", "command"}
                        and node not in limits
                    )
                    or (ast.unparse(node.value) == "press" and node.attr not in {"Arm", "DT", "G"})
                ):
                    v.hit(node, "B1", "no station access in the integrated planner")
                if isinstance(node, ast.Constant) and node.value in {
                    "mass",
                    "seed",
                    "expected",
                    "label",
                    "case",
                    "truth",
                }:
                    v.hit(node, "B1", "no private case input to the planner")
        if path == PICK:
            for node in ast.walk(tree):
                if (
                    isinstance(node, ast.ImportFrom)
                    and node.module in {"sim.nero", "sim.nero_press"}
                    and (
                        ast.unparse(node)
                        not in {"from sim.nero import MOUNTS, SIDES, reach", "from sim.nero_press import Arm, local"}
                    )
                ):
                    v.hit(node, "D2", "only empty-arm planning helpers")
                if isinstance(node, ast.Attribute) and node.attr in {"model", "data", "Station", "layout"}:
                    v.hit(node, "B1", "no station handles in the pick planner")
                if isinstance(node, ast.Constant) and node.value in {"name", "seed", "kind", "layout", "case", "mass"}:
                    v.hit(node, "B1", "no private case information in pick decisions")
        if path in {H05, H05_CASE}:
            for item in ast.walk(tree):
                if isinstance(item, ast.Attribute) and (
                    item.attr in {"run", "step", "command", "trigger", "mj_step", "Station", "model", "data", "ctrl"}
                    or (ast.unparse(item.value) == "h04" and item.attr != "plan")
                ):
                    v.hit(item, "D2", "H05 uses only precomputed H04 plans")
                if (
                    isinstance(item, ast.ImportFrom)
                    and item.module == "sim"
                    and ast.unparse(item)
                    not in {"from sim import nero_handover_h04 as h04", "from sim import nero_handover_h05 as h05"}
                ):
                    v.hit(item, "D2", "only the registered handover plan")
        if path in {V4, V4_TEST}:
            for op in ast.walk(tree):
                if isinstance(op, ast.Attribute) and op.attr in {
                    "Popen",
                    "launch",
                    "start",
                    "run",
                    "drive",
                    "system",
                    "Local",
                    "start_host",
                    "start_background",
                    "write_bytes",
                    "write_text",
                    "unlink",
                    "open",
                    "seal",
                    "send",
                    "main",
                }:
                    if path == V4_TEST and ast.unparse(op) == "v4.main":
                        continue
                    v.hit(op, "D2", "V4 assembly is read-only")
        if path in {OBSERVE, DUAL_SUP}:
            pins = "FIXED" if path == DUAL_SUP else "nero_v4.BINARIES"
            cell = "runner.j02_cell" if path == DUAL_SUP else "runner.nero_v4_cell"
            expected = {
                "start_background": (
                    "[str(binary)]",
                    "subprocess.PIPE",
                    f"base.read(binary, {pins}[BACKDROP])",
                ),
                "start_host": (
                    "[str(binary), str(port), '--audit', '--supervised']",
                    "out",
                    f"base.read(binary, {pins}[HOST])",
                ),
                "start_station": (
                    f"[str(base.PYTHON), '-B', '-s', '-m', '{cell}']",
                    "subprocess.PIPE",
                    "base.read(self.snapshot / CELL, self.cell_pin)",
                ),
            }
            launches = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and _attr(n.func) == "Popen"]
            for fn in ast.walk(tree):
                if not isinstance(fn, ast.FunctionDef) or fn.name not in expected:
                    continue
                args, out, pin = expected.pop(fn.name)
                signature = (
                    f"subprocess.Popen({args}, cwd=self.snapshot, env=self.env, stdin=subprocess.PIPE, "
                    f"stdout={out}, stderr=err, start_new_session=True)"
                )
                for call in list(launches):
                    if (
                        call in ast.walk(fn)
                        and ast.unparse(call) == signature
                        and any(ast.unparse(stmt) == pin and stmt.lineno < call.lineno for stmt in fn.body)
                    ):
                        launches.remove(call)
                        break
            if expected or launches:
                v.hit(ast.Pass(lineno=1), "D2", "only the three pinned supervisor children")
        if path in {HANDOFF, HANDOFF_TEST, PANEL_RUN, PANEL_RUN_TEST}:
            test_driver = path in {HANDOFF_TEST, PANEL_RUN_TEST}
            starts = {"start_host", "start_background", "handoff"}
            original = ast.parse((ROOT / DUAL_SUP).read_text())
            expected = {
                n.name: ast.dump(n) for n in ast.walk(original) if isinstance(n, ast.FunctionDef) and n.name in starts
            }
            found = set()
            for op in ast.walk(tree):
                if isinstance(op, ast.FunctionDef) and op.name in starts:
                    if test_driver or op.name in found or ast.dump(op) != expected.get(op.name):
                        v.hit(op, "D2", "preserve native binary checks, pipes and arguments")
                    found.add(op.name)
                if isinstance(op, ast.ImportFrom) and op.module in {"os", "subprocess"}:
                    v.hit(op, "D2", "no indirect native launchers")
                if isinstance(op, ast.Attribute) and op.attr in {"start_station", "activate", "send_event", "click"}:
                    v.hit(op, "D2", "no station replacement or synthetic input")
            popens = [n for n in ast.walk(tree) if isinstance(n, ast.Attribute) and n.attr == "Popen"]
            if (not test_driver and (found != starts or len(popens) != 2)) or (test_driver and popens):
                v.hit(ast.Pass(lineno=1), "D2", "only the two original native launch methods are permitted")
        if path == COMPACT:
            replacements = [
                ast.unparse(op) for op in ast.walk(tree) if isinstance(op, ast.Call) and _attr(op.func) == "replace"
            ]
            if replacements != ["raw.replace(EXPRESSION, base.canonical(NEW_CSS), 1)"]:
                v.hit(ast.Pass(lineno=1), "D2", "only the compact CSS digest expression may change")
            for op in ast.walk(tree):
                if isinstance(op, ast.Attribute) and op.attr in {
                    "Popen",
                    "exec",
                    "start_host",
                    "start_background",
                    "start_station",
                    "write_bytes",
                    "write_text",
                }:
                    v.hit(op, "D2", "compact layout reuses the original supervisor")
        if path == DUAL_SUP:
            for fn in ast.walk(tree):
                if isinstance(fn, ast.FunctionDef) and fn.name == "start_station":
                    if [ast.unparse(stmt) for stmt in fn.body[2:5]] != [
                        "base.read(self.folder / 'preregistration.json', self.preregistration_pin)",
                        "base.read(self.snapshot / 'mode.json', base.digest(self.mode))",
                        "base.read(self.snapshot / CELL, self.cell_pin)",
                    ]:
                        v.hit(fn, "D2", "bind the mode and preregistration before launching the cell")
        if path == OBS_CELL:
            for item in ast.walk(tree):
                if isinstance(item, ast.Attribute) and item.attr in {
                    "pick",
                    "select",
                    "confirm",
                    "execute",
                    "command",
                    "_decide",
                    "_enabled",
                    "Popen",
                }:
                    v.hit(item, "D2", "observation cannot request a selection")
        if path == FOREGROUND:
            calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and _attr(n.func) == "Popen"]
            starts = [n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == "start_background"]
            expected = (
                "subprocess.Popen([str(binary)], cwd=self.snapshot, env=self.env, stdin=subprocess.PIPE, "
                "stdout=subprocess.PIPE, stderr=err, start_new_session=True)"
            )
            if (
                len(starts) != 1
                or len(calls) != 1
                or calls[0] not in ast.walk(starts[0])
                or ast.unparse(calls[0]) != expected
                or [ast.unparse(stmt) for stmt in starts[0].body[:2]]
                != ["binary = self.snapshot / BACKDROP", "base.read(binary, BACKDROP_SHA)"]
            ):
                v.hit(ast.Pass(lineno=1), "D2", "launch only the pinned standalone background without arguments")
        if path == SUPERVISOR:
            allowed = [
                "[str(PYTHON), '-B', '-s', '-m', 'runner.nero_session']",
                "[str(binary), str(port), '--audit', '--supervised']",
            ]
            calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and _attr(n.func) == "Popen"]
            if len(calls) != 2 or sorted(ast.unparse(c.args[0]) for c in calls if c.args) != sorted(allowed):
                v.hit(ast.Pass(lineno=1), "D2", "only the reviewed cube worker and supervised host may launch")
            for call in calls:
                if (
                    ast.unparse(call.func) != "subprocess.Popen"
                    or len(call.args) != 1
                    or any(
                        k.arg not in {"cwd", "env", "stdin", "stdout", "stderr", "start_new_session"}
                        for k in call.keywords
                    )
                ):
                    v.hit(call, "D2", "no shell or alternate executable")
        if path == PANEL:
            for node in tree.body:
                if isinstance(node, ast.Assign) and any(ast.unparse(t) == "ACTIONS" for t in node.targets):
                    if ast.unparse(node.value) != "('select', 'confirm', 'clear')":
                        v.hit(node, "B1", "the review panel cannot issue skills")
        for n in ast.walk(tree):
            if (
                path in {BAG_PROBE, BAG_PROBE_TEST}
                and isinstance(n, ast.Attribute)
                and n.attr
                in {
                    "step",
                    "trigger",
                    "command",
                    "belt",
                    "Renderer",
                    "run",
                    "probe",
                    "mj_step1",
                    "mj_step2",
                    "save",
                    "savez",
                    "savez_compressed",
                    "write_bytes",
                    "write_text",
                }
            ):
                v.hit(n, "B2", "static bag diagnostics cannot drive, render or export a trial")
            if isinstance(n, ast.Attribute) and n.attr in TRUTH | {"ctrl", "mj_step", "mj_forward", "MjData"}:
                v.hit(n, "B1", "offline cell modules cannot access runtime handles")
            if not isinstance(n, ast.Call):
                continue
            if path in {
                INTERACTIVE,
                SESSION,
                SUPERVISOR,
                FOREGROUND,
                HANDOFF,
                PANEL_RUN,
                COMPACT,
                DUAL_SUP,
                DUAL_CELL,
                OBSERVE,
                OBS_CELL,
                CLICK,
                J_GATE,
                J_GATE_TEST,
                J02,
                J02_TEST,
                J02_STATION,
                J02_STATION_TEST,
            }:
                for kw in n.keywords:
                    if kw.arg in {"source", "operator", "identity"} and ast.unparse(kw.value) != "'unverified'":
                        v.hit(kw, "B1", "diagnostic provenance must remain unverified")
                    if kw.arg in {"score", "certified"} and ast.unparse(kw.value) != "False":
                        v.hit(kw, "B1", "diagnostic sessions cannot score or certify")
            if (
                path
                in {
                    SUPERVISOR,
                    FOREGROUND,
                    SESSION,
                    OBSERVE,
                    OBS_CELL,
                    DUAL_SUP,
                    DUAL_CELL,
                    COMPACT,
                    HANDOFF,
                    PANEL_RUN,
                    HANDOFF_TEST,
                    PANEL_RUN_TEST,
                }
                and isinstance(n.func, ast.Attribute)
                and (
                    n.func.attr
                    in {"system", "popen", "execv", "execve", "execl", "spawnv", "posix_spawn", "posix_spawnp"}
                    or (ast.unparse(n.func.value) == "subprocess" and n.func.attr != "Popen")
                )
            ):
                v.hit(n, "D2", "no alternate launch channels")
            name = n.func.id if isinstance(n.func, ast.Name) else _attr(n.func)
            if name in {"exec", "eval", "__import__", "import_module", "ctypeslib"}:
                v.hit(n, "D2", "no dynamic code in cell inputs or audit")
            if (
                path in {PANEL, J_GATE, J02}
                and name == "HTTPServer"
                and ast.unparse(n) != "HTTPServer(('127.0.0.1', 0), Handler)"
            ):
                v.hit(n, "D2", "review panel is loopback only")
            if path in {
                SELECT,
                POSE,
                SENSE,
                PICK,
                INLET,
                LAYERS,
                TOP_READ,
                FEED_READ,
                P01,
                OUTLINE,
                OFFSET_MOUNT,
                OUTLINE_TEST,
                ROUND_MOTION,
                ROUND_MOTION_TEST,
                PARALLAX,
                PARALLAX_TEST,
                H08,
                H08_TEST,
                P03_READ,
                P03_TEST,
                P04_TEST,
                YAW_PLAN,
                YAW_CASE,
                AXIAL,
                AXIAL_CASE,
                SHUTTLE,
                SHUTTLE_TEST,
                SCRIPT_INTENT,
                SCRIPT_INTENT_CASE,
                COVERAGE,
                JOIN_PLAN,
                PRINT_PLAN,
                J_GATE,
                J_GATE_TEST,
                J02,
                J02_TEST,
                J02_STATION_TEST,
                OPERATOR_TEST,
                TAIL,
                TAIL_TEST,
                DOCK,
                DOCK_TEST,
                PAIR_POLICY,
                STRIP,
                STRIP_TEST,
                SLOPE,
                BRAKE,
                BEADS,
                HINGE,
                HINGE_TEST,
                H05,
                H05_CASE,
                PAIR_CASE,
            } and name in {
                "load",
                "save",
                "savez",
                "open",
                "read_text",
                "read_bytes",
                "fromfile",
            }:
                v.hit(n, "D2", "sensor algorithms take in-memory public inputs only")
            if path in {CLICK, CLICK_TEST} and name in {
                "open",
                "read_text",
                "read_bytes",
                "write_text",
                "write_bytes",
                "input",
                "load",
                "dump",
                "getattr",
            }:
                v.hit(n, "D2", "event comparison is in-memory only")
            if path == CELL_FEED and name == "layer_xml":
                if ast.unparse(n) != "layer_xml('PB', False)":
                    v.hit(n, "B2", "require flexible PB inner and outer layers")
    if path == ENCLOSURE:
        for fn in tree.body:
            if not isinstance(fn, ast.FunctionDef) or fn.name not in {
                "contact_weights",
                "contact_moment",
                "retained_forces",
                "load_check",
                "nearest_pair",
                "point_audit",
                "point_face",
                "prefix_check",
                "ccd_check",
                "matrix_check",
                "contact_audit",
                "identity_check",
                "frame_info",
            }:
                continue
            for node in ast.walk(fn):
                if (
                    isinstance(node, ast.Constant)
                    and isinstance(node.value, str)
                    and re.search(r"KP_rigid|PB_(?:rigid|soft)|dual_scores|^labels?$|^truth$", node.value, re.I)
                ):
                    v.hit(node, "B1", "contact geometry must not depend on sample identity")
                if (
                    isinstance(node, ast.If)
                    and ast.unparse(node.test) == "hashes[xml.name] != result['sha256'][xml.name]"
                ):
                    continue
                if (
                    fn.name == "matrix_check"
                    and isinstance(node, ast.If)
                    and ast.unparse(node.test) == "path.stem == 'base'"
                    and [ast.unparse(x) for x in node.body] == ["match_trace(old, z)"]
                    and not node.orelse
                ):
                    continue
                if isinstance(node, (ast.If, ast.IfExp)) and any(
                    isinstance(item, ast.Attribute) and item.attr in {"name", "stem", "parent"}
                    for item in ast.walk(node.test)
                ):
                    v.hit(node, "B1", "contact selection must not branch on filenames")
    if path == PAIR:
        for n in ast.walk(tree):
            if isinstance(n, ast.Attribute) and n.attr in {
                "decoder",
                "decode",
                "decode_pixels",
                "infer",
                "capture",
                "run",
                "observation",
                "dual_capture",
            }:
                v.hit(n, "B1", "pairing may not rerun inference or native decoding")
            if (
                isinstance(n, ast.Call)
                and _attr(n.func) == "savez_compressed"
                and ast.unparse(n) != "np.savez_compressed(packet, **values)"
            ):
                v.hit(n, "D2", "pairing must use the reviewed packet fields")
    if path == SINGLE:
        single_frame_checks(v, tree)
    if path == DRUM:
        drum_checks(v, tree)
    if path in {VIS, VIS_TEST}:
        visibility_checks(v, tree)
    if path in {INSTANCES, UNWRAP}:
        instance_checks(v, tree)
    if path == SENSOR:
        sensor_checks(v, tree)
    if path in {RS, RS_SCENE}:
        rs_checks(v, tree)
    if path == BENCH:
        for n in ast.walk(tree):
            if isinstance(n, (ast.Attribute, ast.Subscript)) and isinstance(n.ctx, (ast.Store, ast.Del)):
                if ast.unparse(n) not in {"goal[axes]", "goal[grip]", "data.ctrl[:]"}:
                    v.hit(n, "B2", "stock trials may only write control targets")
            if isinstance(n, ast.Attribute) and n.attr in {"add_equality", "attach", "mj_applyFT", "add_joint"}:
                v.hit(n, "B2", "fixed table and free piece only")
    if path == FEED:
        engine_checks(v, tree, src)
    if path in {FEED, FEED_TEST}:
        feed_checks(v, tree)
    if path in {MESH_SCENE, NERO_SCENE}:
        for node in ast.walk(tree):
            if (
                isinstance(node, ast.Assign)
                and any(ast.unparse(t) in {"out", "path", "scene.render.filepath"} for t in node.targets)
                and ast.unparse(node)
                not in {
                    "out = feed.output(a.tag)" if path == MESH_SCENE else "out = feed.output(tag)",
                    "path = out / (stem + '.png')",
                    "scene.render.filepath = str(path)",
                    "scene.render.filepath = str(path.with_suffix('.jpg'))",
                }
            ):
                v.hit(node, "B2", "unexpected mesh output path")
    arm_private = arm_checks(v, tree) if path in ARM_LIBS or path in {SENSE, INLET} else set()
    if path == MIX_FLOW:
        private = {
            "seed",
            "layout",
            "items",
            "print_id",
            "mass",
            "ORDERS",
            "CONTROLS",
            "contacts",
            "qpos",
            "qvel",
            "xpos",
            "xquat",
        }
        for n in ast.walk(tree):
            if (
                isinstance(n, ast.Name)
                and n.id in private
                or isinstance(n, ast.Attribute)
                and n.attr in private
                or isinstance(n, ast.Constant)
                and isinstance(n.value, str)
                and n.value in private
            ):
                v.hit(n, "B1", "mixed controller cannot read fixture or contact history")
    if path in {PANEL_VIEWS, MIX_VIEWS}:
        for n in ast.walk(tree):
            if (
                path == MIX_VIEWS
                and isinstance(n, ast.Attribute)
                and n.attr
                in {"step", "belt", "delivery", "trigger", "controls", "geom_surfacevel", "mj_applyFT", "mj_resetData"}
            ):
                v.hit(n, "B2", "mixed archive readback cannot run a station")
            if (
                path == PANEL_VIEWS
                and isinstance(n, ast.FunctionDef)
                and n.name == "pose"
                and [ast.unparse(x) for x in n.body] == ["data.qpos[:] = q", "mj.mj_forward(model, data)"]
            ):
                arm_private.add(n.body[0].lineno)
            if isinstance(n, ast.Attribute) and n.attr in {"mj_step", "mj_step1", "mj_step2", "run", "ctrl", "command"}:
                v.hit(n, "B2", "sealed panel views cannot actuate or step")
    fk = nero_private_lines(v, tree) if path == NERO else set()
    if path in STATIC_FK:
        fk = face_private_lines(v, tree)
    pragmas, used, out = _pragmas(src), set(), set()
    # Only the three film vertices on the isolated actuator-free coupon at t=0.
    film_initial = None
    coupons = {
        IMPULSE: "60ef0ae52aab3d3c984837df49a38fcc12847b1644e4b7d9e66459d6b1423bfc",
        CAPSULE_PROBE: "b3f6a2c325960c64130c875f19993bace1cb582c13099e2fde9e43d7ab3126b0",
    }
    if path in coupons and hashlib.sha256(src.encode()).hexdigest() == coupons[path]:
        for fn in tree.body:
            if isinstance(fn, ast.FunctionDef) and fn.name == "initial":
                for op in fn.body:
                    if isinstance(op, ast.Assign) and ast.unparse(op) == "data.qvel[:9] = np.tile(velocity, 3)":
                        film_initial = op.lineno
    for line, rule, msg, func in v.hits:
        if film_initial is not None and (line, rule, msg, func) == (film_initial, "B2", "write to qvel", "initial"):
            continue
        p = pragmas.get(line)
        if path in {NERO, *STATIC_FK} and not (
            line in fk
            and func == ("fk" if path in STATIC_FK else "static_fk")
            and msg == "write to qpos"
            and p
            and p.group(2) == "private"
        ):
            p = None
        private_arm = line in arm_private and msg == "write to qpos" and p and p.group(2) == "private"
        fixture = (
            path == REPLAY_TEST
            and msg == f"{B2_WORD.pattern} in a string"
            and func == f"test_{B2_WORD.pattern}_and_nested_cargo"
        )
        if (
            path not in MESH_IMPORTS
            and (path not in SIM_LIMITS or path in {NERO, *STATIC_FK} or private_arm or fixture)
            and p
            and p.group(1) == rule
        ):
            kind = p.group(2)
            if kind == "init" and not (rule != "B1" and v.role == "plant" and func and INIT_FUNC.fullmatch(func)):
                out.add((line, "EX", "init exemption only covers B2/B4 inside an init/reset function of a plant file"))
            elif kind == "private" and not (rule != "B1" and v.role in ("plant", "audit")):
                out.add((line, "EX", f"private exemption only covers B2/B4 in plant or audit files, this is {v.role}"))
            elif kind == "audit" and v.role != "audit":
                out.add((line, "EX", f"audit exemption only applies to audit-role files, this is {v.role}"))
            else:
                used.add(line)
                continue
        out.add((line, rule, msg))
    for line, p in pragmas.items():
        if p is None:
            out.add(
                (line, "EX", "malformed exemption, expected `# policy: allow B1|B2|B4 init|private|audit -- reason`")
            )
        elif line not in used and not any(o[0] == line and o[1] == "EX" for o in out):
            out.add((line, "EX", f"unused exemption for {p.group(1)}"))
    return sorted(out)


def _keys(x, where, pattern):
    if isinstance(x, dict):
        for k, val in x.items():
            if pattern.search(str(k)) and val is not None:
                yield f"{where}:{k}"
            yield from _keys(val, where, pattern)
    elif isinstance(x, list):
        for val in x:
            yield from _keys(val, where, pattern)


def _denominator(rep):
    d = rep.get("denominators", rep.get("denominator"))
    return d.get("total") if isinstance(d, dict) else d


def batch_errors(batch, reports=()):
    """B8 on one batch directory plus report files kept elsewhere. Throughput may only appear for a batch that is
    verifiably continuous, never paused, never lagging and valid; any count needs its fixed denominator."""
    batch = Path(batch)
    files = sorted(f for f in batch.rglob("*") if f.is_file()) + [Path(r) for r in reports]
    try:
        manifest = json.loads((batch / "manifest.json").read_text(encoding="utf-8"))
        lines = (batch / "events.jsonl").read_text(encoding="utf-8").splitlines()
        events = [json.loads(line) for line in lines if line.strip()]
    except (OSError, ValueError) as e:
        return [f"B8 {batch}: unverifiable batch ({type(e).__name__}: {e})"]
    reasons = [] if events else ["no events"]
    if manifest.get("clock") != "continuous":
        reasons.append(f"manifest clock {manifest.get('clock')!r}")
    if manifest.get("valid") is False:
        reasons.append("batch marked invalid")
    dt = manifest.get("dt")
    if dt != 0.002:
        return [f"B8 {batch}: formal batches require dt=0.002 (500 Hz), found {dt!r}"]
    for e in events:
        try:
            if not math.isclose(e["t_sim"], e["step"] * dt, rel_tol=0, abs_tol=1e-9):
                return [f"B8 {batch}: event seq {e.get('seq')} t_sim != step * dt"]
        except (KeyError, TypeError, OverflowError):
            return [f"B8 {batch}: invalid step or t_sim"]
    prev = None
    for e in events:
        if e.get("paused") is not False or e.get("clock") != manifest.get("clock"):
            reasons.append(f"event seq {e.get('seq')} paused={e.get('paused')!r} clock={e.get('clock')!r}")
            break
        try:
            if prev and (e["t_wall_ns"] - prev["t_wall_ns"]) / 1e9 - (e["t_sim"] - prev["t_sim"]) > LAG_S:
                reasons.append(f"event seq {e['seq']}: wall clock ran {LAG_S}+ s ahead with paused=false")
                break
        except (KeyError, TypeError):
            reasons.append(f"event seq {e.get('seq')} lacks step, t_sim or t_wall_ns")
            break
        prev = e
    found, errors = [], []
    for f in files:
        if f.suffix == ".json":
            data = json.loads(f.read_text(encoding="utf-8"))
            keys = list(_keys({k: v for k, v in data.items() if k != "clock"} if f.name == "manifest.json" else data,
                              f.name, THROUGHPUT))  # fmt: skip
            found += keys
            if f.name != "manifest.json" and isinstance(data, dict) and list(_keys(data, f.name, COUNTS)):
                if not isinstance(_denominator(data), int):
                    errors.append(f"B8 {batch}: {f.name} reports counts without a fixed denominator")
                elif isinstance(data.get("items"), list) and _denominator(data) != len(data["items"]):
                    errors.append(
                        f"B8 {batch}: {f.name} denominator {_denominator(data)} != {len(data['items'])} items"
                    )
        elif f.suffix in (".md", ".html", ".txt") and THROUGHPUT.search(
            f.read_text(encoding="utf-8", errors="replace")
        ):
            found.append(f.name)
    if found and reasons:
        errors.append(f"B8 {batch}: throughput reported ({', '.join(found)}) but {'; '.join(reasons)}")
    return errors


def main(argv):
    if argv[:1] == ["--batch"]:  # --batch DIR [REPORT.json ...]: reports kept outside the batch directory
        errors = batch_errors(argv[1], argv[2:])
    else:
        errors = [
            f"{p}:{line}: {rule} {msg}"
            for p in argv
            for line, rule, msg in check_source(p, (ROOT / p).read_text(encoding="utf-8"))
        ]
    print("\n".join(errors) or f"policy: {len(argv)} inputs clean", file=sys.stderr if errors else sys.stdout)
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
