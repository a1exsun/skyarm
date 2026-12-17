import re
import threading
from dataclasses import dataclass

from vision import baseline, camera, decode, uri

A, B = "SA000001", "SA000002"
ROUTES = {A: "传送带 A", B: "货位 B3"}
BIN = "隔离箱"


@dataclass(frozen=True)
class Parcel:
    top: tuple = ()
    side: tuple = ()
    bottom: tuple = ()
    damaged: bool = False
    occluded: bool = False
    blocked: tuple = ()
    budget: int = 14
    contend: bool = False


CASES = {
    "顶标直送": Parcel(top=(A,)),
    "侧标入位": Parcel(side=(B,)),
    "底标抬件": Parcel(bottom=(A,)),
    "底标遮挡": Parcel(bottom=(B,), occluded=True),
    "坏码": Parcel(top=(A,), damaged=True),
    "坏码伴随有效码": Parcel(top=(A,), side=(B,), damaged=True),
    "多码冲突": Parcel(top=(A, B)),
    "跨面冲突": Parcel(top=(A,), bottom=(B,)),
    "无路由": Parcel(side=("SA999999",)),
    "出口阻塞": Parcel(top=(A,), blocked=(ROUTES[A],)),
    "超时": Parcel(bottom=(B,), budget=2),
    "双臂争用": Parcel(top=(A,), contend=True),
    "指令载荷": Parcel(top=("SEND TO X",)),
}


class Zone:
    def __init__(self):
        self.owner = None
        self.lock = threading.Lock()

    def enter(self, arm):
        with self.lock:
            if self.owner is not None:
                return False
            self.owner = arm
            return True

    def leave(self, arm):
        with self.lock:
            if self.owner != arm:
                raise RuntimeError("非持有者解锁")
            self.owner = None


class Reject(Exception):
    pass


def run(p, choose=baseline):
    zone = Zone()
    arms = {"左": "待机", "右": "待机"}
    frames = {
        "top": camera(p.top, "damage" if p.damaged else None),
        "side": camera(p.side),
        "bottom": camera((), "table"),
    }
    history, codes = [], set()
    position, flipped = "台面", False

    def record(action):
        history.append(
            {
                "action": action,
                "arms": arms.copy(),
                "owner": zone.owner,
                "position": position,
                "flipped": flipped,
                "images": {k: uri(v) for k, v in frames.items()},
                "codes": sorted(codes),
            }
        )

    def grip(arm, action):
        nonlocal position
        if not zone.enter(arm):
            raise Reject("互锁拒绝")
        arms[arm] = action
        position = arm + "臂持件"
        record(action)

    def drop(target):
        nonlocal position
        arm = zone.owner
        position = target
        arms[arm] = "待机"
        zone.leave(arm)
        record("放置到" + target)

    def inspect(name):
        try:
            frame = frames[name]
            results = decode(frame)
            for raw in results:
                if not re.fullmatch(rb"SA[0-9]{6}", raw):
                    raise Reject("非法载荷")
                codes.add(raw.decode("ascii"))
            # Count white label headers on the calibrated synthetic face.
            white = [
                frame.getpixel((x, 18)) == (255, 255, 255) for x in range(frame.width)
            ]
            labels = sum(a and not b for a, b in zip(white, [False] + white))
            if len(results) != labels and frame.getpixel((240, 120)) != (71, 85, 105):
                raise Reject("面单未完整解码")
        except Reject:
            raise
        except Exception as exc:
            raise Reject("解码器错误") from exc
        record({"top": "顶视", "side": "侧视", "bottom": "底视"}[name] + "扫码")
        if len(codes) > 1:
            raise Reject("多码冲突")

    record("单件到位")
    pending = ["top", "side"]
    reason = "正常"
    try:
        while True:
            if len(history) > p.budget:
                raise Reject("超时")
            allowed = pending or (["lift"] if not zone.owner else ["regrip_flip"])
            try:
                reply = choose({k: v.copy() for k, v in frames.items()}, tuple(allowed))
            except TimeoutError as exc:
                raise Reject("超时") from exc
            except Exception as exc:
                raise Reject("模型接口错误") from exc
            if (
                type(reply) != dict
                or set(reply) != {"skill"}
                or reply["skill"] not in allowed
            ):
                raise Reject("非法技能")
            skill = reply["skill"]
            if skill in pending:
                pending.remove(skill)
                inspect(skill)
            elif skill == "lift":
                grip("左", "托举")
                if p.contend:
                    if zone.enter("右"):
                        raise RuntimeError("互锁失效")
                    arms["右"] = "等待"
                    record("右臂请求被互锁拒绝")
                    arms["右"] = "待机"
                frames["bottom"] = camera(p.bottom, "fork" if p.occluded else None)
                inspect("bottom")
                # Gray support across the optical axis requires a clear rescan.
                if frames["bottom"].getpixel((240, 120)) != (71, 85, 105):
                    break
            else:
                drop("换抓架")
                grip("右", "侧夹")
                flipped = True
                arms["右"] = "翻转 180°"
                frames["bottom"], frames["top"] = frames["top"], camera(p.bottom)
                frames["side"] = frames["side"].rotate(180)
                record("翻面")
                inspect("top")
                break
        if len(history) - 1 > p.budget:
            raise Reject("超时")
        if not codes:
            raise Reject("无可读码")
        target = ROUTES.get(next(iter(codes)))
        if not target:
            raise Reject("无路由")
        if target in p.blocked:
            raise Reject("出口阻塞")
    except Reject as error:
        reason, target = str(error), BIN
    record(reason)
    if not zone.owner:
        grip("右", "拾取隔离件")
    drop(target)
    return {"result": target, "reason": reason, "steps": history}
