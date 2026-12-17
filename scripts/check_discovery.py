"""Check unittest discovery without importing any test, simulation or grading code."""

import ast
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
# Required modules, classes and critical methods. A green sibling cannot replace a removed stream case.
REQUIRED = {
    "sim": (
        "test_nero_handover.Handover.test_small",
        "test_nero_handover.Handover.test_b9",
        "test_nero_handover.Handover.test_stock",
        "test_feed_rail.Rails.test_only_fixed_boxes",
        "test_nero_pick_layers.LayerTest.test_latch_and_invalid_return",
        "test_nero_pick_layers.LayerTest.test_return",
        "test_nero_pick_layers.LayerTest.test_drop",
        "test_nero_pick_layers.LayerTest.test_first_returns",
        "test_feed_drum.Drum.test_assignment",
        "test_feed_drum.Drum.test_projection",
        "test_feed_drum.Drum.test_neighbor",
        "test_feed_drum.Drum.test_distribution",
        "test_feed_sense.Reobserve.test_fault_latch",
        "test_feed_sense.Reobserve.test_stale_or_ambiguous",
        "test_feed_sense.Reobserve.test_return",
        "test_feed_sense.Adaptive.test_deadline",
        "test_pb_live.Live.test_witness",
        "test_pb_live.Live.test_inputs",
        "test_nero_outfeed.Outfeed.test_probe",
        "test_nero_outfeed.Outfeed.test_press",
        "test_nero_outfeed.Outfeed.test_dock",
        "test_nero_pick.PickTest.test_window",
        "test_nero_pick.PickTest.test_monitor",
        "test_nero_pick.PickTest.test_edge",
        "test_nero_pick.PickTest.test_multiple",
        "test_nero_pick.PickTest.test_select",
        "test_feed_sense.Smooth.test_loss",
        "test_feed_sense.Smooth.test_feedback",
        "test_nero_press.Press.test_fingertip_face",
        "test_nero_press.Press.test_only_fingertips_meet_the_box",
        "test_nero_press.Press.test_controls",
        "test_nero_press.Press.test_feedforward_balances_press_and_weight",
        "test_nero_press.Press.test_tools_mirror_and_face_the_box",
        "test_feed_sense.Arrival.test_neighbor",
        "test_feed_sense.Arrival.test_occlusion",
        "test_feed_sense.Arrival.test_timeout",
        "test_feed_sense.Arrival.test_edge_and_latch",
        "test_nero.Nero.test_planned_paths_are_clear",
        "test_nero.Nero.test_command_writes_ctrl_only",
        "test_nero.Nero.test_reach_round_trip",
        "test_nero.Nero.test_arm_fields_match_stock",
        "test_nero.Nero.test_scene_constraint_rejected",
        "test_nero.Nero.test_changed_asset_rejected",
        "test_feed_cell.FeedCell.test_fixture",
        "test_feed_cell.FeedCell.test_bounds",
        "test_feed_cell.FeedCell.test_reject",
        "test_feed_cell.FeedCell.test_layers",
        "test_mixed_feed.MixedFeed.test_grid_xml",
        "test_mixed_feed.MixedFeed.test_solver_xml",
        "test_mixed_feed.MixedFeed.test_ccd_choices",
        "test_mixed_feed.MixedFeed.test_level_xml",
        "test_mixed_feed.MixedFeed.test_partition_tiles",
        "test_mixed_feed.MixedFeed.test_layer_isolation",
        "test_line",
        "test_interlocks",
        "test_support",
        "test_mixed_feed.MixedFeed.test_boundary_preserves_inputs",
        "test_mixed_feed.MixedFeed.test_only_belt_width_changes",
        "test_mixed_feed.MixedFeed.test_v2_development",
        "test_mixed_feed.MixedFeed.test_closed_skin",
        "test_mixed_feed.MixedFeed.test_placement",
        "test_mixed_feed.MixedFeed.test_refuse_overlap",
    ),
    "perception": (
        "test_under_rectify.RectifyTest.test_height",
        "test_under_rectify.RectifyTest.test_values",
        "test_under_rectify.RectifyTest.test_full_extent",
        "test_under_optics.UnderTest.test_blocked",
        "test_under_optics.UnderTest.test_plane",
        "test_nero_print.ArtworkTest.test_visual_only",
        "test_nero_print.ArtworkTest.test_sight",
        "test_nero_print.ArtworkTest.test_surface",
        "test_nero_print.ArtworkTest.test_pinned",
        "test_belt_select.SelectTest.test_flush_pair_is_not_proof_of_identity",
        "test_belt_select.SelectTest.test_ramp",
        "test_belt_select.SelectTest.test_timestamp",
        "test_belt_select.SelectTest.test_long_curtain",
        "test_belt_select.SelectTest.test_touching",
        "test_belt_select.SelectTest.test_receipt",
        "test_belt_select.SelectTest.test_two",
        "test_belt_pose.PoseTest.test_invalid",
        "test_belt_pose.PoseTest.test_reject",
        "test_belt_pose.PoseTest.test_ambiguous",
        "test_belt_pose.PoseTest.test_square",
        "test_belt_pose.PoseTest.test_order_and_angle",
        "test_drum_unwrap.DrumTests.test_projection_and_depth_rejection",
        "test_drum_unwrap.DrumTests.test_no_inpainting",
        "test_drum_unwrap.DrumTests.test_reject_metadata_and_focal",
        "test_drum_unwrap.DrumTests.test_empty_depth_rejects",
        "test_drum_calibration.Calibration.test_axis",
        "test_drum_calibration.Calibration.test_off_axis_round_trip",
        "test_drum_calibration.Calibration.test_perspective",
        "test_drum_calibration.Calibration.test_clip_and_back_are_distinct",
        "test_drum_calibration.Calibration.test_module_pixel_counts",
        "test_visibility.Visibility.test_layout",
        "test_visibility.Visibility.test_mismatch",
        "test_visibility.Visibility.test_union",
        "test_visibility.Visibility.test_depth_coverage_and_facing",
        "test_unwrap.UnwrapTests.test_fit_from_partial_arc",
        "test_unwrap.UnwrapTests.test_non_cylinder_and_sliver",
        "test_unwrap.UnwrapTests.test_visibility",
        "test_unwrap.UnwrapTests.test_oblique_and_holes",
        "test_unwrap.UnwrapTests.test_strip_is_native_or_missing",
        "test_instances.InstanceTests.test_depth_split_and_seam",
        "test_instances.InstanceTests.test_oblique_registration_and_invalid_depth",
        "test_instances.InstanceTests.test_packet_contract",
        "test_mixed_sensor.MixedSensor.test_rotating_drum_and_opposite_wall",
        "test_mixed_sensor.MixedSensor.test_cap_hides_side",
        "test_mixed_sensor.MixedSensor.test_barycentric_material_point_follows_skin",
        "test_mixed_sensor.MixedSensor.test_no_credit_for_conflict_or_neighbor",
        "test_mixed_sensor.MixedSensor.test_off_axis_arc_and_cap_miss",
        "test_mixed_sensor.MixedSensor.test_oblique_triangle_rejects_behind_and_outside",
        "test_projection",
    ),
    "validation": (
        "test_pick.Pick.test_empty_not_identity",
        "test_pick.Pick.test_slice_not_translation",
        "test_pick.Pick.test_bits",
        "test_pick.Pick.test_public",
        "test_pick.Pick.test_trigger",
        "test_nero.Press.test_press_wrench_and_palm",
        "test_nero.Press.test_uneven_tips",
        "test_nero.Press.test_release_penetration",
        "test_nero.Press.test_missing_tip",
        "test_nero.Press.test_common_drift",
        "test_nero.Press.test_press_roll",
        "test_nero.Press.test_tip_face",
        "test_nero.Nero.test_contact_roles",
        "test_nero.Nero.test_empty",
        "test_nero.Nero.test_stock_mutations",
        "test_nero.Nero.test_still_supported",
        "test_nero.Nero.test_external_support",
        "test_nero.Nero.test_neighbor",
        "test_nero.Nero.test_side_force",
        "test_nero.Nero.test_contact_sign",
        "test_nero.Nero.test_tilted_bottom",
        "test_nero.Nero.test_slip_and_return",
        "test_enclosure.Enclosure.test_contact_weights",
        "test_enclosure.Enclosure.test_contact_moment",
        "test_enclosure.Enclosure.test_missing_force",
        "test_enclosure.Enclosure.test_misaligned_force",
        "test_enclosure.Enclosure.test_grid_clock",
        "test_enclosure.Enclosure.test_grid_ledger",
        "test_enclosure.Enclosure.test_grid_coordinates",
        "test_enclosure.Enclosure.test_single_option",
        "test_enclosure.Enclosure.test_point_face",
        "test_enclosure.Enclosure.test_pair_witness",
        "test_enclosure.Enclosure.test_invalid_indices",
        "test_enclosure.Enclosure.test_witness_mismatch",
        "test_enclosure.Enclosure.test_transform",
        "test_enclosure.Enclosure.test_flat_slide_rotate_stretch_and_fold",
        "test_enclosure.Enclosure.test_clearance",
        "test_enclosure.Enclosure.test_crossing_sheet",
        "test_enclosure.Enclosure.test_all_corners_inside_but_edge_out",
        "test_enclosure.Enclosure.test_control_and_tangent",
        "test_enclosure.Enclosure.test_no_corner_or_edge_in_face",
        "test_validation.Reach",
        "test_validation.Bench",
        "test_mixed.Audit.test_fake_soft",
        "test_mixed.Audit.test_moving_cargo",
        "test_mixed.Audit.test_crossing",
        "test_mixed.Audit.test_cylinder",
        "test_mixed.Audit.test_tamper",
        "test_mixed.Audit.test_neighbour",
        "test_mixed.Audit.test_snap",
        "test_mixed.Audit.test_load",
        "test_mixed.Audit.test_step_refinement",
        "test_mixed.Audit.test_ledger_order",
        "test_mixed.Audit.test_partial_overhang",
        "test_mixed.Audit.test_duplicates_and_wrap",
        "test_mixed.Audit.test_false_arrival",
    ),
    "render": (
        "test_nero_raw.TestNeroRaw.test_mesh",
        "test_nero_raw.TestNeroRaw.test_rotation",
        "test_nero_raw.TestNeroRaw.test_clock",
        "test_feed.TestFeed.test_cut_clock",
        "test_feed.TestFeed.test_cells",
        "test_feed.TestFeed.test_edges",
        "test_feed.TestFeed.test_paths",
        "test_feed.TestFeed.test_ledger",
        "test_feed.TestFeed.test_tampered_states",
        "test_feed.TestFeed.test_times_and_zero_load",
        "test_feed.TestFeed.test_pair_limits",
        "test_feed.TestFeed.test_ray",
    ),
    "telemetry": (
        "test_pick_replay.Audit.test_control",
        "test_pick_replay.Audit.test_terminal",
        "test_pick_replay.Audit.test_segment",
        "test_press_replay.Audit.test_tamper",
        "test_press_replay.Audit.test_timing",
        "test_press_replay.Audit.test_support",
        "test_nero_replay.Audit.test_clock",
        "test_nero_replay.Audit.test_contacts",
        "test_nero_replay.Audit.test_pose",
        "test_nero_replay.Audit.test_rehashed",
        "test_contact_delta.Delta.test_residual",
        "test_contact_delta.Delta.test_damage",
        "test_contact_delta.Delta.test_version",
        "test_mixed_replay.Checks.test_rehashed_ledger",
        "test_mixed_replay.Checks.test_partition_inertia",
        "test_mixed_replay.Checks.test_missing",
        "test_mixed_codec.Codec.test_roundtrip",
        "test_mixed_codec.Codec.test_damage",
        "test_mixed_codec.Codec.test_index",
        "test_mixed_replay.Checks.test_step_and_gap",
        "test_mixed_replay.Checks.test_correction",
        "test_mixed_replay.Checks.test_contact",
        "test_mixed_replay.Checks.test_weld_and_nested_cargo",  # policy: allow B2 audit -- test name
        "test_physbench.Pure.test_stream_rejects_missing_and_rehashed_boundary_errors",
        "test_physbench.Strict.test_stream_rejects_rehashed_contact_and_sensor_across_noncheckpoint_boundary",
        "test_physbench.Strict.test_full_final_segment_keeps_off_period_checkpoint",
    ),
    "cockpit": (
        "test_nero_live.Live.test_return_rejected",
        "test_nero_live.Live.test_return_review_only",
        "test_nero_live.Live.test_loopback_refresh",
        "test_nero_live.Live.test_confirm_binding_and_repeated_id",
        "test_nero_live.Live.test_loss_latches",
        "test_nero_live.Live.test_stop_during_capture_discards_late_verification",
        "test_nero_live.Live.test_preemption",
        "test_nero_live.Live.test_plan_timeout",
        "test_nero_live.Live.test_expired_recheck_and_old_trigger",
        "test_nero_live.Live.test_only_matching_finish_can_complete",
        "test_nero_live.Live.test_reselect",
        "test_nero_live.Live.test_long_thought_fresh_execution_and_lost_return",
        "test_nero_panel.Review.test_single_review_never_enables_grip",
        "test_nero_panel.Review.test_archived_click_must_match_exactly",
        "test_nero_panel.Review.test_archive_and_gateway",
        "test_nero_panel.Review.test_pairing",
        "test_nero_panel.Review.test_ramp_needs_registered_target_speed_and_clock",
        "test_nero_panel.Review.test_neighbor_uncertainty_and_unregistered_curtain",
        "test_nero_panel.Review.test_loss_and_expiry",
        "test_nero_panel.Review.test_binding",
        "test_station.Interlocks.test_continuous_line_requires_fresh_single_clock",
        "test_station.Interlocks.test_continuous_tail_requires_every_outlet_stopped_for_half_a_second",
    ),
    "runner": (
        "test_nero_station.Station.test_return_review_only",
        "test_nero_station.Station.test_five_second_expiry_despite_heartbeat",
        "test_nero_station.Timing.test_source_change",
        "test_nero_station.Timing.test_sustained_lag",
        "test_nero_station.Timing.test_continuous_no_skip",
        "test_nero_station.Station.test_preempt",
        "test_nero_station.Station.test_disconnect",
        "test_nero_station.Station.test_discontinuity",
        "test_nero_station.Station.test_recheck_and_lost",
        "test_batch.CodeHistory",
        "test_batch.SupportConfig",
        "test_batch.ContinuousConfig.test_changed_series_prompt_stops_next_attempt",
        "test_batch.SealedConfig.test_wrong_registration_or_private_fields",
        "test_batch.SealedConfig.test_seal_binds_files_and_registration",
        "test_batch.SealedConfig.test_synthetic_handshake_and_input_tamper",
    ),
    "evaluation": (
        "test_click_audit.Offline.test_diagnostic_only",
        "test_click_audit.Offline.test_missing_or_copied_stream",
        "test_click_audit.Offline.test_reuse_and_reordering",
        "test_click_audit.Offline.test_pin_and_challenge",
        "test_click_audit.Offline.test_takeover_and_privacy",
        "test_click_audit.Offline.test_expiry_and_delay",
        "test_evaluation.Integrity.test_summary_refuses_mixed_and_debug_sources",
        "test_evaluation.Integrity.test_provenance_never_claims_skydive_without_evidence",
        "test_evaluation.Integrity.test_retired_reports_and_script_control",
        "test_evaluation.Integrity.test_human_physics_only",
        "test_evaluation.Integrity.test_plan_source_gate",
        "test_evaluation.Integrity.test_window_receipts_never_upgrade_source",
        "test_support_audit",
        "test_line_audit.Line.test_late_failure_discards_reduction",
        "test_line_audit.Line.test_session_boundaries",
        "test_capture.Synthetic.test_top_scan_receipt",
        "test_sealed.Seal.test_crash_consumes_slot",
        "test_sealed.Seal.test_wrong_binding",
        "test_sealed.Seal.test_seal_requires_same_chain_and_complete_recording",
        "test_sealed.Seal.test_slot_and_registry_chains",
    ),
}


def inventory(directory):
    methods = set()
    # Blender's test_render.py runs in the separate render section.
    folder = ROOT / directory
    paths = (
        [folder / name for name in ("test_feed.py", "test_nero_raw.py")]
        if directory == "render"
        else folder.glob("test*.py")
    )
    for path in paths:
        for cls in ast.parse(path.read_text(), filename=str(path)).body:
            if not isinstance(cls, ast.ClassDef):
                continue
            for fn in cls.body:
                if isinstance(fn, (ast.FunctionDef, ast.AsyncFunctionDef)) and fn.name.startswith("test"):
                    ident = f"{path.stem}.{cls.name}.{fn.name}"
                    if ident in methods:
                        raise ValueError(f"duplicate test: {ident}")
                    methods.add(ident)
    return methods


def missing(directory, log=None):
    methods = inventory(directory)
    gaps = {
        prefix
        for prefix in REQUIRED[directory]
        if not any(case == prefix or case.startswith(prefix + ".") for case in methods)
    }
    if log is not None:
        # A method docstring can put the result on the following line. Skips are separately rejected by check.sh.
        seen = {
            ident
            for method, ident, status in re.findall(r"^(test\w*) \((\w+\.\w+\.test\w+)\)(.*)$", log, re.M)
            if ident.endswith("." + method) and "skipped" not in status
        }
        gaps.update(methods - seen)
    return sorted(gaps)


if __name__ == "__main__":
    folders = [sys.argv[1]] if len(sys.argv) > 1 else REQUIRED
    log = Path(sys.argv[2]).read_text() if len(sys.argv) > 2 else None
    errors = [f"{d}/{case}" for d in folders for case in missing(d, log)]
    if errors:
        sys.exit("missing from test inventory or discovery: " + ", ".join(errors))
