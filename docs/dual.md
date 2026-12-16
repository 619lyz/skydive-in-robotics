# Dual-arm guide · 双臂仿真指南

[Lift the pot · 双臂抬锅](https://619lyz.github.io/skydive-in-robotics/dual/) · [Stack two blocks · 积木堆叠](https://619lyz.github.io/skydive-in-robotics/dual/?task=stack_blocks_two)

Choose **双臂仿真** on the home page. For offline use, keep the `web/` directory intact and open [`web/dual/index.html`](../web/dual/index.html). Two Franka Panda arms share a MuJoCo scene. The main view shows both arms, and each wrist camera shows one grasp.

在首页选择「双臂仿真」。离线使用时，保留完整的 `web/` 目录，打开 `web/dual/index.html`。两台 Franka Panda 共用一个 MuJoCo 场景。用主视角观察双臂配合，用左右腕相机检查各自的抓取位置。

## First lift · 第一次抬锅

The default practice layout places each gripper above a handle. 初始练习布局中，两只夹爪分别位于两侧锅柄上方。

1. Keep **世界系** (world), select **20 mm** and enable **双臂同步** (sync). 保持「世界系」，选 **20 mm**，开启「双臂同步」。
2. On either panel, tap **Z−** six times, then **闭合** (close). 在任一侧点 **Z− 六次**，再点「闭合」。
3. Check both wrist views. With a handle between each pair of fingers, both openings should read about **36 mm**. Tap **Z+** six times and check that the pot clears the table and stays level. 从腕相机确认两侧都夹住锅柄，开度各约 **36 mm**。点 **Z+ 六次**，观察锅底是否离桌、锅身是否保持水平。

For **积木堆叠**, place the red block inside the four corner marks, stack the green block on top, then open both grippers. 做「积木堆叠」时，先把红色积木放在桌面四角标记内，再把绿色积木叠在上面，松开双爪。

## Controls · 操控

Each end effector (EEF) is a parallel gripper. Its tool center point (TCP) lies between the fingers. 每条臂的末端执行器（EEF）是平行夹爪，工具中心点（TCP）位于两指之间。

| Control · 控件 | English | 中文 |
| --- | --- | --- |
| L / R · 双臂同步 | The arms start independent. Sync sends the same increment or gripper command to both. Press Esc to unlink. | 默认独立控制。同步后，任一侧的增量和夹爪指令都会发给双臂。按 Esc 取消同步。 |
| X, Y, Z · Rx, Ry, Rz | Translate the TCP or rotate about it. Steps start at 5 mm and 1°. Pick a preset or type a value and press Enter. Hold ± to repeat. Touchscreens support multiple buttons at once. | 平移 TCP 或绕 TCP 旋转。默认步长为 5 mm 和 1°。点选步长，或输入数值后按回车。长按 ± 连续操作，触屏支持同时按多个按钮。 |
| 世界系 · World | Both arms share fixed axes. In the initial view, +X points right, +Y away from you and +Z up. | 两臂共用固定坐标轴。初始视角下，+X 向右，+Y 朝画面深处，+Z 向上。 |
| 工具系 · Tool | Each gripper follows its own axes. At startup, the two tool +X axes point in opposite directions. | 各臂沿自身夹爪坐标轴运动。初始姿态下，两臂工具系的 +X 方向相反。 |
| 闭合 / 张开 · Gripper | Close, open or adjust the gap by 1 mm with ±. The readout shows the measured gap. | 点击闭合、张开，或用 ± 每次微调 1 mm。数字显示实测开度。 |
| 主视角 · Camera | Drag to orbit, Shift-drag to pan, scroll to zoom and double-click to reset the camera. The control axes stay fixed relative to the selected frame. | 拖动旋转视角，按住 Shift 拖动平移，滚轮缩放，双击复位。切换视角不改变控制坐标系。 |

## Browser API · 网页接口

Run this in the dual-arm page console after loading the initial layout. Both grippers move up 5 mm while the right one closes by 10 mm. 在双臂页面初始布局加载完成后，在浏览器控制台运行以下示例。两个夹爪同时上移 5 mm，右夹爪同时合拢 10 mm。

```js
const arms = window.skydive;
const state = arms.step({
  left:  { ee: [0, 0, 5, 0, 0, 0] },
  right: { ee: [0, 0, 5, 0, 0, 0], frame: 'world', gripper: -10 },
});
console.log(state.left.tcp.positionMm, state.right.gripperMm);
const { main, leftWrist, rightWrist } = arms.observe();
```

`step()` validates all requested arms before moving either and returns measured feedback. An omitted arm keeps its target. On-screen sync and step sizes apply only to the controls.

`step()` 先校验所有指定手臂的动作，再一起发令并返回实测反馈。未指定的手臂维持原目标。界面上的同步开关和步长只影响屏幕控件。

| Field · 字段 | English | 中文 |
| --- | --- | --- |
| `ee` | `[dx, dy, dz, rx, ry, rz]` gives a translation in mm and a rotation vector in degrees. Maximum vector lengths are 300 mm and 90° per step. | 前三项为平移量（mm），后三项为旋转向量（度）。每步两个向量的长度上限分别为 300 mm 和 90°。 |
| `frame` | `world` by default, or `tool` using the gripper axes at the start of the step. | 默认 `world`。选 `tool` 时采用动作开始时的夹爪坐标轴。 |
| `gripper` | Add mm to the measured gap. Positive opens, negative closes. Target range is 0–80 mm. Zero or omission keeps the previous command. | 相对实测开度的毫米增量，正开负合，目标范围 0–80 mm。填 0 或省略会保留原指令。 |

`getState()` returns `sceneId`, `instruction`, `revision`, `left` and `right`. Each arm reports `jointsDeg`, `gripperMm`, `tcp.positionMm` relative to the center of the tabletop and `tcp.quaternion` in XYZW order. `observe()` adds three PNG data URLs to the state. Use `capture('leftWrist')` for one view.

`getState()` 返回任务标识、任务说明、指令编号和左右臂反馈。各臂反馈包括关节角、实测开度、以桌面中心为原点的 TCP 世界坐标和 XYZW 顺序的四元数。`observe()` 返回 `state` 和三路 PNG 数据网址。可用 `capture('main')`、`capture('leftWrist')` 或 `capture('rightWrist')` 单独取图。

## Repeat a layout · 复现布局

The crossed arrows shuffle the layout. The circular arrow restores the current layout. To repeat a setup across sessions, choose a scene ID and seed in advance. Call `arms.selectScene('stack_blocks_two', 42)` with your chosen values. Seed 0 selects the practice layout. Seeds 1–4294967295 generate layouts in this simulator. Use `arms.listScenes()` for task IDs, `arms.reset()` to restart and `arms.resetView()` to reset only the camera.

交叉箭头随机换布局，回转箭头重置当前布局。跨会话复现实验时，先指定任务标识和种子，用 `arms.selectScene('stack_blocks_two', 42)` 这样的调用载入。种子 0 对应练习布局，1–4294967295 生成本项目的随机布局。用 `arms.listScenes()` 查看任务标识，`arms.reset()` 重置场景，`arms.resetView()` 仅复位镜头。

## Scope and credits · 仿真范围与来源

Each arm uses inverse kinematics. Contact and friction determine the grasp. Check the images for slipping or collisions. The API omits object poses, contact flags and task scores. For screen-only trials, give the agent access only to the screen and input devices.

两臂分别求解逆运动学，抓取取决于接触和摩擦。请从画面检查滑动和碰撞。接口不提供物体位姿、接触标志或任务分数。做纯视觉测试时，只向智能体开放屏幕与输入权限。

The tasks adapt RoboTwin 2.0 [Lift Pot](https://robotwin-platform.github.io/doc/tasks/lift_pot.html) and [Stack Blocks Two](https://robotwin-platform.github.io/doc/tasks/stack_blocks_two.html) using the [upstream layout rules](https://github.com/RoboTwin-Platform/RoboTwin/tree/11702113eb0ef07d57222e2de88770d020b925c5/envs) under the [MIT license](../web/licenses/RoboTwin-LICENSE.txt). This browser simulation uses its own geometry, camera poses, base placement, physics and random sequence. The pot and lid form one rigid body. Results apply to this simulator only.

两项任务参考 RoboTwin 2.0 的抬锅、积木堆叠及布局采样规则，沿用上游 MIT 许可。网页版使用自建几何体、相机与基座布局、物理参数和随机序列。锅盖与锅身为同一刚体。实验结果仅适用于本仿真环境。
