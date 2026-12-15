"""测试已打开的仿真页。会重置模拟状态，并在退出时切回原场景和控制面板。"""
import argparse
import base64
import math
import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "bridge"))
from example import call as rpc


def check(condition, message):
    if not condition:
        raise AssertionError(message)


def near(a, b, tol=0.002):
    return len(a) == len(b) and all(abs(x - y) < tol for x, y in zip(a, b))


def call(method, *args):
    """Check every response, including the snapshots returned by motion commands."""
    result = rpc(method, *args)
    if method == "listScenes":
        check(isinstance(result, list) and all(
            isinstance(s, dict) and {"id", "title", "instruction"} <= s.keys()
            and s.keys() <= {"id", "title", "instruction", "ref"}
            and all(isinstance(v, str) and v for v in s.values()) for s in result),
            "场景列表应仅包含公开的场景说明")
        return result
    if method == "capture":
        check(isinstance(result, str) and result.startswith("data:image/png;base64,"),
              "单相机接口应仅返回图像")
        return result
    if method == "observe":
        check(set(result) == {"state", "main", "wrist"}, "双相机接口包含未公开字段或缺少数据")
        state = result["state"]
    else:
        state = result
    check(set(state) == {"revision", "jointsDeg", "tcp", "gripperMm", "sceneId",
                         "sceneTitle", "instruction", "controls"},
          f"{method} 状态字段不符合公开接口")
    tcp = state["tcp"]
    check(set(tcp) == {"positionMm", "rpyDeg", "quaternion"}
          and set(state["controls"]) == {"joint", "ee"}
          and all(type(v) is bool for v in state["controls"].values()),
          f"{method} 返回的末端或控制面板字段异常")
    for values, size in ((state["jointsDeg"], 7), (tcp["positionMm"], 3), (tcp["rpyDeg"], 3),
                         (tcp["quaternion"], 4), ([state["gripperMm"]], 1)):
        check(isinstance(values, list) and len(values) == size and
              all(type(x) in (int, float) and math.isfinite(x) for x in values),
              f"{method} 机器人测量值异常")
    check(type(state["revision"]) is int and all(
        isinstance(state[k], str) and state[k] for k in ("sceneId", "sceneTitle", "instruction")),
        f"{method} 场景说明或版本号异常")
    return result


def test_scene(scene):
    start = call("selectScene", scene["id"])
    check(start["sceneId"] == scene["id"] and start["sceneTitle"] == scene["title"]
          and start["instruction"] == scene["instruction"], "切换场景后任务说明不一致")
    moved = call("step", {"joints": [1, 0, 0, 0, 0, 0, 0], "gripper": -5})
    check(near(moved["jointsDeg"], [start["jointsDeg"][0] + 1, *start["jointsDeg"][1:]])
          and moved["gripperMm"] == start["gripperMm"] - 5, "场景切换后增量控制异常")
    obs = call("observe")
    # Separate RPC calls may straddle a physics tick. The position can change
    # by a final decimal place as the servos settle, even at the same revision.
    observed = obs["state"]
    check(all(observed[k] == moved[k] for k in moved if k not in ("tcp", "jointsDeg"))
          and near(observed["jointsDeg"], moved["jointsDeg"], 2e-5)
          and near(observed["tcp"]["positionMm"], moved["tcp"]["positionMm"], 2e-5)
          and same_rotation(observed["tcp"]["quaternion"], moved["tcp"]["quaternion"])
          and all(abs(math.remainder(a - b, 360)) < 2e-5
                  for a, b in zip(observed["tcp"]["rpyDeg"], moved["tcp"]["rpyDeg"])),
          "同步观测与控制结果不一致")
    for key in ("main", "wrist"):
        png = base64.b64decode(obs[key].split(",")[1], validate=True)
        check(png.startswith(b"\x89PNG") and struct.unpack(">II", png[16:24]) == (640, 400),
              f"{key} 相机返回异常")
    check(obs["main"] != obs["wrist"], "相机画面相同")
    restored = call("reset")
    check(restored["sceneId"] == scene["id"] and restored["gripperMm"] == start["gripperMm"]
          and near(restored["jointsDeg"], start["jointsDeg"])
          and near(restored["tcp"]["positionMm"], start["tcp"]["positionMm"])
          and near(restored["tcp"]["quaternion"], start["tcp"]["quaternion"]),
          f"{scene['title']} 重置异常")
    print("通过 ", scene["title"], "场景切换、动作、同步双相机观测及重置")


def test_controls():
    both = {"joint": True, "ee": True}
    for patch, expected in ((both, both),
                            ({"joint": False}, {"joint": False, "ee": True}),
                            (both, both),
                            ({"ee": False}, {"joint": True, "ee": False})):
        call("setControls", patch)
        check(call("getState")["controls"] == expected, f"控制面板开关异常 {patch}")
    print("通过  独立切换关节与末端控制面板")


def test_step():
    # Compare one combined call with the corresponding low-level operations.
    for frame in ("world", "tool"):
        home = call("reset")
        action = {"joints": [1, 0, 0, 0, 0, 0, -2], "ee": [2, -1, 3, 0, 0, 0.5],
                  "frame": frame, "gripper": -4}
        call("setJoints", [x + dx for x, dx in zip(home["jointsDeg"], action["joints"])])
        call("moveEE", action["ee"], frame)
        expected = call("setGripper", home["gripperMm"] + action["gripper"])
        call("reset")
        call("step", action)
        actual = call("getState")
        check(near(actual["jointsDeg"], expected["jointsDeg"])
              and near(actual["tcp"]["positionMm"], expected["tcp"]["positionMm"])
              and actual["gripperMm"] == expected["gripperMm"], f"{frame} 联合增量异常")
        call("step", {"gripper": 2})
        after = call("getState")
        check(after["gripperMm"] == actual["gripperMm"] + 2
              and near(after["jointsDeg"], actual["jointsDeg"]), "单独夹爪增量异常")
    print("通过  基座系和工具系的关节、末端、夹爪联合增量")


def multiply(a, b):
    """Quaternion product in the public [x, y, z, w] order."""
    x, y, z, w = a
    u, v, t, r = b
    return [w*u + x*r + y*t - z*v, w*v - x*t + y*r + z*u,
            w*t + x*v - y*u + z*r, w*r - x*u - y*v - z*t]


def same_rotation(a, b):
    # Unit quaternions q and -q describe the same rotation.
    return near(a, b, 2e-5) or near(a, [-x for x in b], 2e-5)


def test_motion():
    home = call("reset")
    angles = home["jointsDeg"]
    for j in range(7):
        after = call("jogJoint", j + 1, 1)
        target = angles.copy()
        target[j] += 1
        check(near(after["jointsDeg"], target), f"J{j+1} 正向运动异常")
        back = call("jogJoint", j + 1, -1)
        check(near(back["jointsDeg"], angles), f"J{j+1} 反向运动异常")
    print("通过  7 个关节的正反向控制")

    for frame in ("world", "tool"):
        for axis in range(6):
            st = call("reset")["tcp"]
            d = [0] * 6
            d[axis] = 5 if axis < 3 else 1
            mid = call("moveEE", d, frame)["tcp"]
            # Derive the expected pose only from the robot's reported TCP.
            q = st["quaternion"]
            displacement = d[:3]
            if frame == "tool":
                inv = [-x for x in q[:3]] + [q[3]]
                displacement = multiply(multiply(q, displacement + [0]), inv)[:3]
            expected = [x + dx for x, dx in zip(st["positionMm"], displacement)]
            check(near(mid["positionMm"], expected), f"{frame} 轴 {axis} 平移异常")
            dq = [math.sin(math.radians(x) / 2) for x in d[3:]]
            dq.append(math.cos(math.radians(sum(d[3:])) / 2))
            expected_q = multiply(dq, q) if frame == "world" else multiply(q, dq)
            check(same_rotation(mid["quaternion"], expected_q), f"{frame} 轴 {axis} 旋转异常")
            back = call("moveEE", [-v for v in d], frame)["tcp"]
            check(near(back["positionMm"], st["positionMm"])
                  and same_rotation(back["quaternion"], q), "末端回程异常")
        print("通过 ", frame, "坐标系的六维增量")

    call("reset")
    call("setGripper", 40)
    check(call("getState")["gripperMm"] == 40, "夹爪状态异常")
    for camera in ("main", "wrist"):
        call("capture", camera)
    print("通过  夹爪与单相机接口")


def run(all_scenes=False):
    scenes = call("listScenes")
    ids = [s["id"] for s in scenes]
    check(len(ids) == len(set(ids)) and all(s["title"] for s in scenes)
          and {"spatial03", "spatial06", "block", "can", "ring"} <= set(ids), "场景列表异常")
    start = call("getState")
    original = start["sceneId"]
    check(original in ids, "当前场景不在场景列表中")
    try:
        if not all_scenes:
            call("selectScene", next(i for i in ids if i != original))
        for scene in scenes:
            if all_scenes or scene["id"] == original:
                test_scene(scene)
        test_controls()
        test_step()
        test_motion()
        print("通过  所有响应均符合公开接口的数据字段约定")
    finally:
        call("selectScene", original)
        call("reset")
        call("setControls", start["controls"])
        final = call("getState")
        check(final["sceneId"] == original and final["controls"] == start["controls"],
              "未能恢复原场景和控制面板")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--all", action="store_true", help="依次验证全部场景的动作、双相机观测和重置，默认验证当前场景")
    args = parser.parse_args()
    try:
        run(args.all)
    except (RuntimeError, AssertionError) as exc:
        raise SystemExit(str(exc)) from exc
