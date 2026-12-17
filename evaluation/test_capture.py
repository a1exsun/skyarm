"""Synthetic AX snapshots only. No access to running applications."""

import base64
import json
import pathlib
import sys
import tempfile
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import capture as c  # noqa: E402


class Synthetic(unittest.TestCase):
    def setUp(self):
        root = c.ROOT / "evaluation/out"
        root.mkdir(exist_ok=True)
        tmp = tempfile.TemporaryDirectory(dir=root)
        self.addCleanup(tmp.cleanup)
        self.out = pathlib.Path(tmp.name).resolve() / "00.json"
        self.prompt = "Synthetic task 123"
        self.args = c.options(
            [
                "--browser-pid",
                "112",
                "--window-id",
                "343",
                "--launcher-pid",
                "114",
                "--seconds",
                "7",
                "--bundle",
                c.BUNDLE,
                "--title",
                c.TITLE,
                "--out",
                str(self.out),
                "--prompt-sha256",
                c.sha(self.prompt.encode()),
            ]
        )
        self.chrome = f'''App=com.google.Chrome (pid 112)
Window: "{c.TITLE}", App: Google Chrome.
0 standard window {c.TITLE}
 1 container {c.TITLE}
 2 scroll area
 3 HTML content {c.TITLE}
 4 container, Text: {c.TITLE} 仿真时钟 29.8 s 当前件 待命 本件用时 0.0
 5 text 挑战码 {"a" * 32}'''
        self.launcher = f"""App={c.BUNDLE} (pid 114)
Window: "Skydive Launcher", App: Skydive.
0 system dialog Skydive Launcher
 2 scroll area, Secondary Actions: scroll up, scroll down
 3 text entry area (settable) Instructions {self.prompt}, Placeholder: Control computer
 4 button Stop Skydive
 5 button Speak to Skydive
 6 text Control computer
 9 button Dismiss usage notice
 10 text Usage Weekly usage · 25%
The focused UI element is 0 system dialog Skydive Launcher."""
        self.tick = 0
        self.calls = []
        self.wid = 343

    def test_instruction_scroll(self):
        field = f"text entry area (settable) Instructions {self.prompt}, Placeholder: Control computer"
        buttons = ["increment arrow button", "decrement arrow button", "increment page button", "decrement page button"]
        digest = self.args.prompt_sha256
        for v in ("0", "0.75", "1", "1.00"):
            rows = [field, "scroll bar " + v, "value indicator " + v, *buttons]
            self.assertEqual(c.launcher_state(rows, digest), ("idle", True))
        for v in ("-1", "1.01", "nan", "0.5 private", "2"):
            with self.assertRaises(ValueError):
                c.launcher_state([field, "scroll bar " + v, "value indicator " + v, *buttons], digest)
        for bad in (
            rows[:-1],
            rows[:-1] + ["unknown button"],
            rows + rows[1:],
            rows[1:] + [field],
            [field, rows[1], "value indicator 0", *buttons],
            [field.replace(self.prompt, "wrong"), *rows[1:]],
        ):
            with self.assertRaises(ValueError):
                c.launcher_state(bad, digest)

    def fetch(self, cmd, timeout):
        self.calls.append(cmd)
        browser = "pid:112" in cmd
        tree = self.chrome if browser else self.launcher
        if self.tick >= 1:
            if browser:
                tree += "\n 8 text #9 0022abcd start done"
                if self.tick >= 2:
                    tree += "\n 20 text #11 2211abcd item_done done"
            else:
                tree = tree.replace(" " + self.prompt, "") + "\n 7 container Working"
        return {
            "snapshot": {"treeText": tree},
            "screenshotStatus": {"metadata": {"windowId": self.wid if browser else 444}},
            "screenshot": {"data": base64.b64encode(b"\xff\xd8\xffsynthetic\xff\xd9").decode()},
        }

    def collect(self):
        def wait(seconds):
            self.tick += seconds

        return c.collect(self.args, self.fetch, lambda: self.tick, wait)

    def test_heading_gauge_and_results(self):
        rows = [
            "HTML content " + c.TITLE,
            "heading 挑战码 " + "a" * 32,
            "heading 扫码位（底扫读底面，侧扫读朝向它的侧面）",
            "pop up button 视角, Value: 工位近景",
            "radio button (settable) 左臂, Value: 1",
            "axlistmarker, Value: •",
            "column header 单号",
            "button 量规纠偏吸取",
            "container, Text: 本批前件已读 · 无",
            "heading 扫码原文（本件） 与前件同码",
            "text 承托 复吸已退叉 · 载荷 0 / 0 N · XYZ 0/0/0 mm · 外展 0/0 mm",
            "text 完成 quarantine_required support=recovered offset_x=0 mm",
            "text 忙 · 排队 0 pick_aligned · 执行中",
            "heading #11 2211abcd pick_aligned done",
            "text 完成 held offset_x=42 mm",
            "text #12 scan_bottom ok：SA12345678",
            "heading 本件已结束 · 只读 · 来源 skydive",
            'text #10 2211abcd pick_aligned {"cam":"top","u":0.5,"v":0.6}',
        ]
        self.assertEqual(c.station_state(rows), ("a" * 32, [(11, "2211abcd", "pick_aligned", "done")]))
        for extra in ("container Translate this page?", "text 私人内容", "button Close"):
            with self.assertRaises(ValueError):
                c.station_state([*rows, extra])

    def test_top_scan_receipt(self):
        rows = [
            "HTML content " + c.TITLE,
            "heading 挑战码 " + "a" * 32,
            "button 抓前顶扫",
            "text #12 scan_top ok：SA12345678 clear",
            "text #15 abcde123 scan_top done",
        ]
        self.assertIn((15, "abcde123", "scan_top", "done"), c.station_state(rows)[1])
        for extra in ("button 抓前顶扫 private", "text #16 abcde124 scan_unknown done"):
            with self.assertRaises(ValueError):
                c.station_state(rows + [extra])

    def test_two_windows(self):
        self.collect()
        raw = self.out.read_text()
        self.assertNotIn(self.prompt, raw)
        data = json.loads(raw)
        self.assertEqual(data["input_sha256"], self.args.prompt_sha256)
        self.assertEqual(len(data["receipts"]), 2)
        self.assertEqual(len(data["events"]), 3)
        for cmd in self.calls:
            self.assertEqual(cmd[:6], [c.ORCA, "computer", "get-app-state", "--environment", "local", "--json"])
            self.assertNotIn("--restore-window", cmd)
            self.assertIn(cmd[7], ["pid:112", "pid:114"])
            if cmd[7] == "pid:112":
                self.assertEqual(cmd[8:10], ["--window-id", "343"])
        with self.assertRaises(ValueError):
            self.collect()

    def test_launcher_working_title_only(self):
        base = ["text entry area (settable) Instructions, Placeholder: Control computer"]
        rows = [
            "image",
            "container Working",
            "text 处理仿真包裹",
            "button Dismiss usage notice",
            "text Usage Weekly usage · 32%",
        ]
        self.assertEqual(c.launcher_state(base + rows, self.args.prompt_sha256), ("working", False))
        for extra in (["image"], ["text 处理仿真包裹"], ["container Working", "text 其他任务"]):
            with self.assertRaises(ValueError):
                c.launcher_state(base + extra, self.args.prompt_sha256)

    def test_local_reply(self):
        self.args.reply_sha256 = c.sha(b"ab12cd34")

        def fetch(cmd, timeout):
            r = self.fetch(cmd, timeout)
            if self.tick >= 2 and "pid:112" in cmd:
                r["snapshot"]["treeText"] += "\n 21 heading 本件已结束 · 只读"
                if self.tick == 2:
                    r["snapshot"]["treeText"] += "\n 22 text field (settable) 本地答复内容\n 23 button 确认本地答复"
                    r["snapshot"]["treeText"] += "\n 25 text 短码、单号、出口用单个空格分隔。仅在此窗口显示一次。"
                else:
                    r["snapshot"]["treeText"] += "\n 24 heading 本地答复 ab12cd34 SA12345678 A"
            return r

        result = c.collect(self.args, fetch, lambda: self.tick, lambda s: setattr(self, "tick", self.tick + s))
        self.assertEqual(result["events"][-1]["local_reply"]["code"], "SA12345678")
        self.assertNotIn("ab12cd34", self.out.read_text())
        self.assertIsNone(result["final_text"])
        rows = ["HTML content " + c.TITLE, "heading 挑战码 " + "a" * 32, "heading #11 2211abcd item_done done"]
        answer = "heading 本地答复 ab12cd34 SA12345678 A"
        for extra in ([answer], ["heading 本件已结束 只读", answer.replace("ab12", "beef")]):
            with self.assertRaises(ValueError):
                c.station_view(rows + extra, self.args.reply_sha256)

    def test_sanitized_stop(self):
        self.launcher += "\n 55 text PRIVATE"
        with self.assertRaises(ValueError):
            self.collect()
        raw = (self.out.with_suffix(".images") / "stopped.json").read_text()
        self.assertNotIn("PRIVATE", raw)
        self.assertEqual(json.loads(raw)["stage"], "launcher_ax")
        self.assertEqual(json.loads(raw)["reason"], "unknown_Launcher_content")

    def test_stop_before_pixels(self):
        for k, (attr, old, new) in enumerate(
            [
                ("launcher", self.prompt, "other"),
                ("launcher", "container", "container"),
                ("chrome", c.TITLE, "Inbox"),
                ("chrome", "pid 112", "pid 113"),
                ("launcher", c.BUNDLE, "other.bundle"),
                ("chrome", "挑战码", "private"),
                ("launcher", "button Stop Skydive", "text unrelated"),
                ("chrome", "scroll area", "text unrelated"),
            ]
        ):
            self.args.out = self.out.parent / f"bad{k}.json"
            prev = getattr(self, attr)
            setattr(self, attr, prev.replace(old, new) if old != new else prev + "\n 23 text unrelated")
            with self.assertRaises(ValueError):
                self.collect()
            setattr(self, attr, prev)
        self.assertTrue(all("--no-screenshot" in cmd for cmd in self.calls))

    def test_reject_paths_and_changed_launcher_id(self):
        with self.assertRaises(ValueError):
            c.image_data({"screenshot": {"path": str(self.out)}})

        def switch(cmd, timeout):
            r = self.fetch(cmd, timeout)
            if "pid:114" in cmd and "--no-screenshot" not in cmd:
                r["screenshotStatus"]["metadata"]["windowId"] = 445
            return r

        with self.assertRaisesRegex(ValueError, "Launcher window changed"):
            c.collect(self.args, switch)
        self.assertFalse(self.out.exists())

    def test_reject_suffix_collision(self):
        def collide(cmd, timeout):
            r = self.fetch(cmd, timeout)
            tree = r["snapshot"]["treeText"]
            r["snapshot"]["treeText"] = tree.replace("2211abcd", "0022abcd")
            return r

        with self.assertRaisesRegex(ValueError, "suffix collision"):
            c.collect(self.args, collide, lambda: self.tick, lambda seconds: setattr(self, "tick", self.tick + seconds))
        self.assertFalse(self.out.exists())

    def test_window_and_symlink(self):
        self.wid = 345
        with self.assertRaises(ValueError):
            self.collect()
        self.assertEqual(len(self.calls), 1)
        self.out.symlink_to(self.out.parent / "missing")
        with self.assertRaises(ValueError):
            self.collect()
        self.assertEqual(len(self.calls), 1)


if __name__ == "__main__":
    unittest.main()
