# R550 动捕控制中心

在 Windows 上运行的 R550 动捕与车辆控制页面。提供动捕＋单车、双车同屏、1v1 裁判和 JES 自主对局。

## 目录和依赖

此仓库对应 SDK 的 `outputs/动捕控制中心`。放入 SDK 时，保持下列目录关系。

```text
outputs/
├── 动捕控制中心/          本仓库
├── R550_点击控制/          车端程序、SSH 启动器和场地配置
└── XingYing_动捕接收/      星影接收器和本机配套 SDK
```

- Windows 使用 Python 3.11。车辆控制依赖 SDK 中的 SSH 启动器及其依赖，星影动捕依赖对应的 Windows SDK。
- 「1v1 裁判」和「JES 自主对局」还会读取 `3v3_gazebo_demo/1v1_gazebo` 中的 `referee.html`、`jes_match.html`，以及 `3v3_gazebo_demo/3v3_tactical_upgrade/jes_search.py`。根据自己的检出位置调整 `control_center.py` 中的 `REFEREE_ROOT`。
- `vehicles.json` 和 `heading_31181.json` 是当前场地的车辆绑定和 B1 航向标定。换车或换场地时按对应环境核对车辆网络地址、刚体和航向。

## 启动

准备好配套目录后，在 Windows 上运行 `启动动捕控制中心.cmd`，浏览器打开 [控制中心](http://127.0.0.1:18879/mocap/)。B1 也可以用 `启动B1动捕控制中心.cmd` 单独连接。SSH 凭据由各成员在自己的 Windows 启动器界面输入或保存。
