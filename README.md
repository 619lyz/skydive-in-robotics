# Skydive in Robotics

Can OpenAI Skydive complete simulated robot manipulation tasks using only two camera views and on-screen controls?

只看双路相机画面、只用屏幕控件，OpenAI Skydive 能完成机械臂仿真任务吗？

**[Project home · 项目首页](https://619lyz.github.io/skydive-in-robotics/)**　·　[Open simulator · 直达仿真台](https://619lyz.github.io/skydive-in-robotics/#sim)　·　[操作与接口指南](docs/guide.zh-CN.md)　·　[逆运动学与观测边界](docs/kinematics.zh-CN.md)

## Skydive in action · 仿真演示

Both recordings show the main camera, wrist camera and controls at 3× speed. 两段演示均以 3 倍速播放，保留主视角、腕部相机和操控台。

| Bowl on plate · 黑碗放上白盘 | Ring on peg · 圆环套入立柱 |
| :---: | :---: |
| ![The gripper moves the black bowl onto the white plate · 夹爪将黑碗放到白盘上](docs/demos/bowl-on-plate.gif) | ![The gripper lowers the blue ring over the peg · 夹爪将蓝色圆环套入立柱](docs/demos/ring-on-peg.gif) |

## Try it · 开始实验

Use a computer for the simulator. Phones show a desktop recommendation and a link to star the project on GitHub. 手机仅显示电脑端使用提示和 GitHub Star 入口。

Select **进入仿真** on the start screen or press Esc. The six end-effector controls start open and the joint controls start collapsed. Choose one of five tasks in the upper left. MuJoCo runs locally in WebAssembly, and Three.js renders both camera views. The interface is in Chinese. You can operate the arm yourself or start Skydive separately.

在开屏页选择「进入仿真」或按 Esc，默认进入「按钮控制」，展开六维末端增量，收起关节角控制。点击左上角的场景名选择任务。浏览器在本地运行 MuJoCo 物理仿真，Three.js 渲染两路画面。可以自己操作，也可以单独启动 Skydive 来测试。

[![Franka Panda with main and wrist cameras and end-effector controls · 主视角、腕部相机与独立操控区](docs/preview.png)](https://619lyz.github.io/skydive-in-robotics/#sim)

| Mode · 模式 | Controls · 操作 | Feedback · 反馈 |
| --- | --- | --- |
| Drag · 拖拽控制 | Drag XYZ arrows or rotation rings. Use **精细** for smaller motions. 拖动箭头平移，拖动圆环旋转，选「精细」微调。 | Main and wrist cameras. 主视角与腕部相机。 |
| Buttons · 按钮控制 | Adjust seven joints or six end-effector increments. Click a step size or type a custom value. Hold to repeat or press multiple buttons at once on a touchscreen. 用眼睛图标切换面板。点选步长或直接输入数值，支持长按和多点同时按压。 | Cameras, joint angles, tool pose and gripper width. 两路画面、关节角、末端位姿和夹爪开度。 |

### [Focus mode · 简约模式](https://619lyz.github.io/skydive-in-robotics/#focus)

For Skydive tests, select **进入简约模式** in the simulator prompt. To pick a task and controls first, dismiss the prompt and click **简约模式** in the toolbar when ready. Only the two camera views and active controls remain. Drag the main view to rotate the camera or double-click it to restore the default view. Include the task goal in your prompt. Press Esc or use the small icon next to the gripper controls to return without resetting the simulation.

用 Skydive 测试时，推荐点击仿真台提示里的「进入简约模式」。也可以先关闭提示，选好任务和操控方式，再点右上角「简约模式」。简约模式只保留两路画面和当前展开的操控台。拖动主画面可以换视角，双击可恢复默认视角。请在指令里写清任务目标。按 Esc 或点夹爪区的收起图标可返回，场景不会重置。

### Prompt for Skydive · 测试指令模板

> Complete this task — [insert the goal]. Use the six end-effector controls and the gripper. Use only the two camera views and the on-screen controls. Check both views after releasing the object. Report what you see and any uncertainty. Do not reset, inspect the source or use an API.

> 请完成【填写任务目标】。使用六维末端增量和夹爪，只看两路相机画面，只用屏幕控件。松开夹爪后，从两个视角检查结果，说明你看到了什么、还有哪些不确定的地方。不要重置、查看源码或调用程序接口。

Grasping depends on contact and friction. The operator judges success from the images. For a screen-only trial, limit the agent to screen and input access. The source and developer tools can reveal the scene.

抓取由接触和摩擦决定，任务结果由观察者根据画面判断。做纯视觉测试时，应只给被测端屏幕与输入权限。源码和开发者工具可以查看场景信息。

## [Feedback · 问题反馈](https://github.com/619lyz/skydive-in-robotics/issues?tab=readme-ov-file)

[Open a GitHub issue · 提交问题](https://github.com/619lyz/skydive-in-robotics/issues/new?tab=readme-ov-file) with the scene, controls, steps and what happened. Issues are public. Leave out personal information.

在电脑开屏页点击「问题反馈」，登录 GitHub 后即可提交。建议写清任务场景、操控方式、操作步骤和实际结果。内容公开可见，请勿上传个人信息。

## Scope · 实验范围

This is an independent simulation project. Two tasks follow the goals of [LIBERO-Spatial 03 and 06](https://github.com/Lifelong-Robot-Learning/LIBERO/blob/master/libero/libero/benchmark/libero_suite_task_map.py). The scenes, camera setup and initial states are custom. The other three tasks are original. Results are specific to this simulator.

这是独立开发的仿真项目。两项任务参考 LIBERO-Spatial 第 3、6 项的目标，场景、相机和初始状态由本项目重建。另有三项自定义任务。测试结果不能与官方 LIBERO 成功率直接比较。项目只控制模拟机械臂。

## Run locally · 本地运行

Download the repository, extract it and open [`web/index.html`](web/index.html) in a browser with WebGL and WebAssembly. Keep the `web/` folder intact. Use a modern browser with DecompressionStream support. No build step is required.

下载并解压仓库，保留完整的 `web/` 目录，双击 `web/index.html` 即可离线使用。无需编译或安装 Python。

| Directory · 目录 | Contents · 内容 |
| --- | --- |
| [`web/`](web/) | Browser app, source, assets and dependencies · 网页、源码、模型与依赖 |
| [`docs/`](docs/) | Task demos, controls, API and simulation limits · 任务演示、操作指南、接口与仿真边界 |
| [`bridge/`](bridge/) | Optional local Python service and example · 可选的本机 Python 服务与示例 |
| [`tests/`](tests/) | Kinematics, contact physics and browser integration · 运动学、接触物理与网页联调测试 |

<details>
<summary>Developer commands · 开发与测试</summary>

Run from the repository root. The browser console exposes `window.skydive`. The Python bridge only serves a local browser session.

在仓库根目录执行命令。浏览器控制台可使用 `window.skydive`。Python 接口仅连接本地服务打开的页面。

```sh
# Node.js 24
node tests/test_ik.cjs
node tests/test_physics.cjs

# Python 3.9+
python3 bridge/server.py
```

Open [localhost](http://127.0.0.1:8765/) and keep it in the foreground. In a second terminal, run the integration test. It resets the simulation.

打开上面的本地网址，保持页面在前台。另开终端运行联调测试，测试会重置场景。

```sh
python3 tests/smoke_test.py --all
```

For maintainers, GitHub Pages serves the root of the `gh-pages` branch. Publish the committed `web/` directory from `main` with the commands below.

维护者在 `main` 上提交改动后，用以下命令同步源码和网页。GitHub Pages 只发布 `gh-pages` 分支里的网页文件。

```sh
git push origin main
git subtree push --prefix=web origin gh-pages
```

</details>

## License · 许可

Original code is available under the [MIT License](LICENSE). MuJoCo, the Panda model, Three.js, the GitHub Octicon and the wood texture retain their [upstream licenses and notices](web/licenses/).

原创代码采用 MIT 许可证。物理引擎、机械臂模型、渲染库、GitHub 图标及木纹贴图遵循各自的许可条款。
