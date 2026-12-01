# 3V3 战术对抗升级版

打开 `comparison.html` 查看新版全英文 JES × MARL 交互对比。可切换红蓝队方法、播放、倍速、拖动时间轴，观察六车动作、目标线、后方弱点、弹丸与裁判事件。原 `index.html` 保留为此前规则基线的展示。

打开 `camera_preview.html` 可查看 R550 车载 RGB 六视角的**界面示意**。示意中彩色车辆和墙面是页面图形，不是 Gazebo 摄像头图像。真正的七视角同步网页由完成一次 Gazebo 回合后自动生成在对应 `results/.../camera_dashboard.html`。

## 本次交付状态

- 已实现裁判、JES 联合进化搜索、MARL 共享参数独立 Q 学习、六车 Gazebo 场景、Gazebo 原生 transport 运行器和录制器。
- 28 项裁判、策略和安全距离测试通过，Python 文件语法检查通过；SDF 用标准 XML 解析通过。这些检查不代表 Gazebo 插件运行验证。
- `comparison.html` 包含红 JES / 蓝 MARL 和红 MARL / 蓝 JES 两段 **简化运动学预览**，不是 Gazebo 实录。两段分别发生 4 次、6 次有效后方命中；换边样本只有各 1 场，尚不能宣称哪种策略更强。
- 当前工具账号 `CodexSandboxOffline` 看不到真实用户账号的 Ubuntu 发行版，未能完成本轮 Gazebo 运行和新版视频。不要为此重装用户原有 WSL。
- **命名说明**：JES = Joint Evolutionary Search（联合进化搜索）。这是本项目自行实现的在线搜索策略，不是 ros-claw/microduck 中的 Jev 决策模型；现有视频与实验结果也不能称作该模型的结果。搜索器每次在最多 3 台车的联合宏动作空间中用 16 个候选、5 代选择/交叉/变异，按短期预测位置、后方角度、队形拥挤及瞄准机会打分。
- MARL 为共享参数独立表格 Q 学习：每车使用距离档位、后方机会、后方威胁、自身低血量和拥挤状态五项观测，从压迫、左右绕后、防御、瞄准五个宏动作中选取；加入运动奖励、停滞与间距惩罚后重新训练 350 回合，保存为 `marl_q_policy.json`。这不是 MAPPO/QMIX，也不是神经网络策略。
- 两种方法共用相同的局部轨迹控制和开火/裁判接口。当前使用全局准确位姿，无感知遮挡或通信延迟模型。对抗两种换边各仅一次，不能据此比较胜率。

## 算法改进

1. 每 0.8 秒联合枚举最多 27 组目标组合：距离、后方接近代价、低血量优先、重复目标惩罚、换目标迟滞。击毁后立即重新分配。
2. 按存活机器人重分配压迫、左翼和右翼角色；进入接近、绕后、瞄准、防御、解困状态。
3. 由位姿差分平滑估计速度，求解直线弹丸的提前量；车头固定炮口，弹丸不追踪目标。
4. 每车评估 35 组线速度/角速度候选，以 0.8 秒预测轨迹评分目标进展、车体间距、边界和瞄准方向。执行前再用共用安全层预测 0.32 秒内的车间距离；低优先级车先让行，必要时双方停止平移。预测碰撞过滤不构成安全证明，物理碰撞仍由 Gazebo 负责。
5. 队友与残骸遮挡时抑制射击；裁判对所有车体计算相对运动的连续线段碰撞，取最早接触。同一步伤害一起结算。
6. JES 宏动作评分惩罚预测间距违规；分道目标引导车从侧翼进入目标后方。持续约 2 秒位移不足时，车切换到外侧通道破局约 3.5 秒，再按正常策略重新选目标。

## 一格安全距离的定义与验证

场地网格每格 1 米。“相隔一格”在这里定义为**车体保守外缘之间至少 1 米**。车身加车轮的保守平面半径约 0.583 米，控制阈值取 **2.18 米车心距**。不论同队还是异队、运动中还是残骸，均纳入距离检查。离线两段回放分别测得最小车心距 **2.1823 米**、**2.1850 米**，记录的低于阈值步数均为 0；有平移指令的步数占比为 99.9%、100%。网页展示安全圈、让行和外侧通道破局状态。由于 Gazebo 尚未实跑，真实物理车体的间距与刹车性能仍需实测；实际安全距离不能仅凭简化运动学回放保证。

## R550 车载 RGB 相机

场景现为每车各装 1 台车头 RGB 相机，另有 1 台顶视相机。小车相机设置集中在 `r550_rgb_config.py`，当前值为 **640×360、10 fps、水平视场角 90°、相对底盘基座前移 0.48 米、抬高 0.16 米、俯仰 -0.08 弧度**。这是为现有仿真车体选的**暂定参数**，不是已核实的 R550 厂商规格；拿到实物后需要测量安装位置与镜头参数，再更新配置。

Gazebo 话题为 `/arena3v3/red1/rgb` … `/arena3v3/blue3/rgb`。录制器把六路 RGB 与顶视相机按 10 Hz 仿真时间轴保存到 `results/<回合名>/rgb_cameras/`：七个 MP4、`seven_view_mosaic.mp4`、`timestamps.json` 和 `camera_manifest.json`。如果相机帧率达不到 10 Hz，会重复上一帧真实图像，并在时间戳文件里记录帧龄；不会用位姿动画冒充相机画面。`camera_dashboard.html` 可切换主视角，六路缩略图与顶视图随时间轴同步；它需要与 `rgb_cameras` 文件夹放在一起。若七路视频编码落后于仿真，录制器会同步跳过部分输出帧以保持控制循环运行，并在 manifest 的 `grid_frames_skipped` 中报告数量。视频播放时间此时不等于连续仿真时间；网页依据 `timestamps.json` 显示实际仿真时刻。七视角合成视频在比赛结束后制作，结束时可能需要额外等待。旧的 `3v3_JES_MARL_offline.html` 是**自包含的二维回放**，不含这七路视频。若要在另一台电脑看真实相机画面，请复制整个 `results/<回合名>` 文件夹；七路 90 秒视频不适合强塞进单个 HTML。

## 规则

16×16 米封闭场地，每车 2 HP，后方 ±45° 弱点，单次命中损失 1 HP。前侧装甲挡弹。炮口前置 0.72 米，弹速 8 米/秒，从炮口起射程 6 米，冷却 1 秒。队友挡弹但不掉血；击毁后停车并保留车体。90 秒超时按全队剩余 HP 判胜，相同则平局。血量与弹丸由虚拟裁判管理，车体由 Gazebo 物理模拟。

## 在用户自己的 Windows PowerShell 运行

进入本文件夹后执行，默认红队 JES、蓝队 MARL：

```powershell
powershell -NoProfile -File .\RUN_GAZEBO.ps1
```

交换双方方法：

```powershell
powershell -NoProfile -File .\RUN_GAZEBO.ps1 -Red MARL -Blue JES
```

使用同一新版算法运行两车：

```powershell
powershell -NoProfile -File .\RUN_GAZEBO.ps1 -Size 1
```

也可直接在已经能够访问 ROS Jazzy 的 WSL 终端运行（路径按实际文件夹调整）：

```bash
bash /mnt/c/Users/lenovo/Desktop/3v3_gazebo_demo/3v3_tactical_upgrade/gazebo/launch/run_3v3.sh 3
```

需要已有 Gazebo Sim 8、ROS Jazzy 环境提供的 gz.transport13 / gz.msgs10、Pillow 和 ffmpeg。无需 MATLAB 许可证参与这版 Python 控制器运行。Gazebo 以 headless-rendering 运行，渲染开销较大，请等待传感器就绪；原生 Gazebo GUI 不是此启动器的一部分。

成功后 `results/gazebo_3v3_JES_vs_MARL/`（换边时为 `results/gazebo_3v3_MARL_vs_JES/`）产生 `match.json`、七路真实相机 MP4、`seven_view_mosaic.mp4`、时间戳文件和 `camera_dashboard.html`。只有日志出现 `MATCH_COMPLETE_3V3` 且 match.json 内 completed=true 才表示该回合完成；失败中断的日志不能作为有效比赛。旧版顶视 HUD 视频默认关闭以减少多路相机运行负担，需要时在 `run_3v3.py` 命令后加 `--legacy-video`。低相机帧率时按仿真时间保持上一帧真实图像，并记录帧龄，录像不是每一帧都独立渲染。运行结束旧的二维网页不会自动替换预览数据。

## 已完成回合的合成视频补生成

如果七路相机 MP4 和 `camera_dashboard.html` 已生成，但赛后 FFmpeg 合成失败，不需要重跑 Gazebo。在 WSL 中执行：

```bash
python3 /mnt/c/Users/lenovo/Desktop/3v3_gazebo_demo/3v3_tactical_upgrade/camera_recording.py --rebuild-mosaic /mnt/c/Users/lenovo/Desktop/3v3_gazebo_demo/3v3_tactical_upgrade/results/gazebo_3v3_JES_vs_MARL
```

成功后检查 `rgb_cameras/seven_view_mosaic.mp4` 大于 0 字节，`camera_manifest.json` 的 `mosaic_video` 为 `seven_view_mosaic.mp4`。此命令只读取已有七路视频，生成合成视频，不改变比赛结果。

## 中文单文件离线分享

桌面原文件夹中的 `3V3_JES_vs_MARL_中文离线演示.html` 已将七路相机 MP4、七视角合成 MP4、时间戳、真实 Gazebo 比赛日志，以及 `comparison_data.js` 的两组简化二维策略对照回放嵌入同一个 HTML。收件人只需收到这一个文件，直接用支持 MP4 的 Chrome 或 Edge 打开；无需 Gazebo、MATLAB、网络或旁边的 `rgb_cameras` 文件夹。压缩包版本只包含同一个 HTML，便于聊天软件传输。

页面的“Gazebo 实录”可在真实相机和同一回合的位姿战术图之间切换；战术图标出目标连线、后方弱区、安全圈、弹丸和低于间距阈值的车对。“JES / MARL 对照”来自简化二维运动学数据，可换边、调倍速、看统计。两类结果分别标注来源，不能用二维零违规回放推断真实 Gazebo 一定安全。本次 Gazebo 实测最小车心距 2.0767 米，52 个采样时刻低于 2.18 米阈值。

以后可在 WSL 中进入工程目录，针对新回合重新生成：

```bash
cd /mnt/c/Users/lenovo/Desktop/3v3_gazebo_demo/3v3_tactical_upgrade
python3 make_camera_dashboard.py results/gazebo_3v3_JES_vs_MARL --language zh --embed-videos --include-comparison --output ../3V3_JES_vs_MARL_中文离线演示.html
```

## 验证和复现

```bash
python3 -m unittest discover -s . -p test_upgrade.py -v
python3 build_scene_3v3.py --size 3
python3 preview_rollout.py
python3 train_marl.py --episodes 350
python3 compare_methods.py
```

主要文件：`policy_methods.py`（JES/MARL 推断）、`train_marl.py`（训练）、`tactics.py`（共同底层控制）、`combat_rules_3v3.py`（裁判）、`run_3v3.py`（Gazebo）、`build_scene_3v3.py`（场景）、`compare_methods.py`（简化对比预览）。旧版 1V1 工程保留，不覆盖原视频。

后续有效验证应包含：真实 Gazebo 完整回合、互换队伍初始条件、多种初始队形和重复试验，记录每帧车心最小距离、阈值违规次数、命中率、有效后方攻击比例、存活率与计算耗时。实际 Gazebo 运行器已在 match.json 中加入最小实测间距与违规次数；目前尚无本轮 Gazebo 结果。

