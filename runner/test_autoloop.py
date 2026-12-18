"""The unattended loop's idle detection and batch summary, on fake desk states and fake grades. No Skydive, no desk."""

import unittest
from unittest import mock

from runner import autoloop


def state(item=5000, commands=0, history=(), message="ready", force=0.0):
    arms = {side: dict(finger_n=[force, force + 1]) for side in ("left", "right")}  # the weaker finger is the grip
    return dict(item=item, commands=commands, history=list(history), message=message, arms=arms)


class Idle(unittest.TestCase):
    def test_silence_on_a_parcel_nudges_after_the_idle_time_and_then_again(self):
        w = autoloop.Watch(90)
        self.assertIsNone(w.feed(state(), 0))
        self.assertIsNone(w.feed(state(), 89))
        self.assertEqual(w.feed(state(), 90), "nudge")
        self.assertIsNone(w.feed(state(), 120))
        self.assertEqual(w.feed(state(), 180), "nudge")

    def test_a_command_resets_the_clock_and_the_nudge_count(self):
        w = autoloop.Watch(90)
        w.feed(state(), 0)
        self.assertEqual(w.feed(state(), 90), "nudge")
        self.assertIsNone(w.feed(state(commands=1, history=["left arm moving"]), 100))
        self.assertIsNone(w.feed(state(commands=1, history=["left arm moving"]), 189))
        self.assertEqual(w.feed(state(commands=1, history=["left arm moving"]), 190), "nudge")
        self.assertEqual(w.nudges, 1)

    def test_the_same_outcome_twice_still_counts_as_a_command(self):
        w = autoloop.Watch(90)
        w.feed(state(commands=1, history=["left gripper close"]), 0)
        self.assertIsNone(w.feed(state(commands=2, history=["left gripper close"] * 2), 80))
        self.assertIsNone(w.feed(state(commands=2, history=["left gripper close"] * 2), 169))

    def test_three_silent_periods_restart_skydive_with_the_prompt(self):
        w = autoloop.Watch(90)
        w.feed(state(), 0)
        acts = [w.feed(state(), t) for t in (90, 180, 270)]
        self.assertEqual(acts, ["nudge", "nudge", "restart"])

    def test_no_parcel_up_means_nothing_to_wait_for(self):
        w = autoloop.Watch(90)
        w.feed(state(), 0)
        self.assertIsNone(w.feed(None, 200))
        self.assertIsNone(w.feed(state(item=5001), 210))
        self.assertIsNone(w.feed(state(item=5001), 299))
        self.assertEqual(w.feed(state(item=5001), 300), "nudge")

    def test_a_new_parcel_alone_does_not_clear_the_nudges(self):
        w = autoloop.Watch(90)
        w.feed(state(), 0)
        w.feed(state(), 90)
        w.feed(state(), 180)
        w.feed(state(item=5001), 200)
        self.assertEqual(w.feed(state(item=5001), 290), "restart")

    def test_a_skydive_waiting_for_input_is_nudged_sooner(self):
        w = autoloop.Watch(90)
        w.feed(state(), 0)
        self.assertIsNone(w.feed(state(), 19, waiting=True))
        self.assertEqual(w.feed(state(), 20, waiting=True), "nudge")

    def test_waiting_is_read_from_the_microphone_button(self):
        self.assertTrue(autoloop.waiting(["Mute microphone · ⌘D", "Listening"]))
        self.assertFalse(autoloop.waiting(["Stop Skydive", "仿真分拣快递", "Listening"]))
        self.assertFalse(autoloop.waiting(None))

    def test_a_usage_checkpoint_with_quota_left_is_continued_and_anything_else_waits(self):
        self.assertEqual(autoloop.usage(["Usage", "Paused · 50% of weekly limit left", "Continue"]), "continue")
        self.assertEqual(autoloop.usage(["Paused · 0% of weekly limit left", "Continue"]), "wait")
        self.assertEqual(autoloop.usage(["Weekly limit reached"]), "wait")
        self.assertEqual(autoloop.usage(["Weekly limit reached", "Buy credits"]), "halt")
        self.assertEqual(autoloop.usage(["Paused · 5% of weekly limit left", "Add credits"]), "halt")
        self.assertIsNone(autoloop.usage(["Usage", "Listening", "仿真分拣快递"]))
        self.assertIsNone(autoloop.usage(None))

    def test_an_informational_quota_banner_does_not_stop_the_nudges(self):
        banner = ["Mute microphone · ⌘D", "Listening", "Dismiss usage notice", "Weekly limit · 40% left", "Usage"]
        self.assertIsNone(autoloop.usage(banner))
        self.assertEqual(autoloop.usage(["Dismiss usage notice", "Weekly limit · 0% left", "Usage"]), "wait")
        self.assertEqual(autoloop.usage(["Weekly limit · 40% left", "Weekly limit reached"]), "wait")
        self.assertEqual(autoloop.usage(["Weekly limit · 40% left", "Buy credits"]), "halt")
        self.assertEqual(autoloop.usage(["Weekly limit · 40% left", "Upgrade plan"]), "wait")

    def test_any_credits_text_halts_the_loop(self):
        shown = ["Stop Skydive", "Dismiss usage notice", "Using credits", "Usage"]  # 05:17 on the second Mac
        self.assertEqual(autoloop.usage(shown), "halt")
        with (
            mock.patch.object(autoloop, "fetch", return_value=None),
            mock.patch.object(autoloop, "skyctl", return_value=dict(shown=shown)),
            mock.patch.object(autoloop, "log") as log,
            mock.patch.object(autoloop.time, "sleep") as sleep,
        ):
            with self.assertRaises(autoloop.Halt):
                autoloop.monitor(lambda: True, autoloop.Watch(90), autoloop.Counter())
        self.assertEqual(log.call_args.args[0], "halt")
        sleep.assert_not_called()  # no 30-minute wait

    def test_a_contact_stop_without_a_command_is_not_activity(self):
        w = autoloop.Watch(90)
        w.feed(state(commands=3), 0)
        self.assertIsNone(w.feed(state(commands=3, message="stopped: arms held, belt off"), 50))
        self.assertEqual(w.feed(state(commands=3, message="stopped: arms held, belt off"), 90), "nudge")

    def test_peak_gripper_force_is_kept_per_item_and_arm(self):
        w = autoloop.Watch(90)
        w.feed(state(force=2.5), 0)
        w.feed(state(force=0.0, commands=1), 1)
        w.feed(state(item=5001, force=0.2), 2)
        self.assertEqual(w.forces, {5000: {"left": 2.5, "right": 2.5}, 5001: {"left": 0.2, "right": 0.2}})


def grade(actual, expected, commands):
    return dict(actual=actual, expected=expected, correct=actual == expected, commands=commands)


class Summary(unittest.TestCase):
    records = [
        dict(grade=grade("A", "A", 12), history=["left arm moving", "refused: outside left arm reach"],
             forces={"left": 3.0, "right": 0.0}),
        dict(grade=grade("B", "Q", 9), history=["stopped: left_link6 touched feed_belt"], forces={"left": 0.1}),
        dict(grade=grade(None, "B", 4), history=["refused: outside left arm reach", "refused: gripper already closed"],
             forces={}),
        dict(grade=grade(None, "Q", 0), history=[], forces={}),
        dict(grade=dict(error="Traceback"), history=[], forces={}),
    ]  # fmt: skip

    def test_a_batch_counts_outcomes_commands_refusals_and_grips(self):
        s = autoloop.summarise(self.records)
        self.assertEqual(
            {k: s[k] for k in ("items", "correct", "wrong_lane", "no_lane", "grader_errors", "untouched", "commands")},
            dict(items=5, correct=1, wrong_lane=1, no_lane=2, grader_errors=1, untouched=1, commands=25),
        )
        self.assertEqual(
            {k: s[k] for k in ("ab_items", "ab_correct", "q_items", "q_correct")},
            dict(ab_items=2, ab_correct=1, q_items=2, q_correct=0),
        )
        self.assertEqual(s["refusals"], {"outside left arm reach": 2, "gripper already closed": 1})
        self.assertEqual(s["stops"], {"left_link6 touched feed_belt": 1})
        self.assertEqual(s["peak_force_n"], [3.0, 0.1, 0.0, 0.0, 0.0])
        self.assertEqual(s["gripped"], 1)

    def test_rolling_totals_add_counts_and_reasons_across_batches(self):
        one = autoloop.summarise(self.records) | dict(n=1, seed=5000, nudges=2)
        two = autoloop.summarise(self.records[:1]) | dict(n=2, seed=5005, restarts=1)
        t = autoloop.total([one, two])
        self.assertEqual((t["batches"], t["items"], t["correct"], t["nudges"], t["restarts"]), (2, 6, 2, 2, 1))
        self.assertEqual(t["refusals"], {"outside left arm reach": 3, "gripper already closed": 1})
        self.assertNotIn("seed", t)

    def test_one_line_per_batch(self):
        s = autoloop.summarise(self.records) | dict(nudges=2)
        text = autoloop.line(1, 5000, s)
        self.assertIn("batch 1 seed 5000: 1/5 correct (A/B-coded 1/2, Q-coded 0/2), 1 wrong lane, 2 in no lane", text)
        self.assertIn("refusals 3, gripped 1, nudges 2, restarts 0", text)


if __name__ == "__main__":
    unittest.main()
