# Changelog · 更新日志

[Home · 项目首页](https://619lyz.github.io/skydive-in-robotics/) · [Single arm · 单臂](https://619lyz.github.io/skydive-in-robotics/#sim) · [Dual arms · 双臂](https://619lyz.github.io/skydive-in-robotics/dual/)

## 2026-12-16 · Dual-arm simulation · 双臂仿真

- **Two new tasks.** Lift a pot by its handles or stack the green block on the red one. Both tasks start with a practice layout. Shuffle to try another layout or reset to repeat the current one.
- **Three camera views.** Drag the main view to change the angle. Use the two wrist cameras to check each grasp.
- **Independent or synchronized control.** Move and rotate each gripper in six dimensions. Enable sync to send the same command to both arms. Press Esc to unlink them. The JavaScript API can also move the two arms in different directions in one step.
- **Home page.** Choose either simulator from the two blue buttons. The existing single-arm and focus-mode links still work.

- **新增两项任务**　双臂夹住两侧锅柄抬锅，或把绿色积木叠在红色积木上。首次进入使用练习布局，支持随机换布局和重置当前布局。
- **三路相机**　拖动主视角观察双臂配合，通过左右腕相机分别检查抓取位置。
- **独立与同步控制**　每只夹爪都能独立平移、旋转和开合。开启「双臂同步」后，操作任一侧就能同时控制两臂，按 Esc 取消同步。JavaScript 接口支持在同一步给两臂发送不同动作。
- **首页入口**　用两个蓝色按钮选择「单臂仿真」或「双臂仿真」。原有的单臂和简约模式直达链接继续可用。

These browser tasks adapt RoboTwin 2.0 layouts for MuJoCo. 两个任务参考 RoboTwin 2.0 的布局，在浏览器里用 MuJoCo 运行，结果仅适用于本项目。

[Dual-arm guide and API · 双臂操作与接口](docs/dual.md) · [Lift a pot · 双臂抬锅](https://619lyz.github.io/skydive-in-robotics/dual/) · [Stack two blocks · 积木堆叠](https://619lyz.github.io/skydive-in-robotics/dual/?task=stack_blocks_two)

## 2026-12-15 · Single-arm simulation · 单臂仿真

- Five Franka Panda tasks with a main camera and a wrist camera. Choose joint controls, end-effector increments or the drag controls. Focus mode keeps the camera views and selected controls on screen.
- 首次发布五项 Franka Panda 单臂任务。通过主视角和腕部相机观察，可选关节角、末端增量或拖拽控制。简约模式只保留两路画面与选中的控件。

[Single-arm guide · 单臂操作与接口](docs/guide.zh-CN.md) · [Focus mode · 简约模式](https://619lyz.github.io/skydive-in-robotics/#focus)
