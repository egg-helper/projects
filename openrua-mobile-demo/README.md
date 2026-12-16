# Mobile demo 复现

本项目的历史实验包括 Panda-Omron 底盘小角度旋转，以及双目 RGB-D 局部点云采集。下面的命令从 `<项目根目录>` 执行。ROS 2 Humble、MuJoCo、Panda-Omron 模型、相机标定、机器人分割掩码和 RViz 显示配置已接入本机环境。

## 1. 启动仿真并查看相机

```bash
./openrua-sim mobile --suite CloseBlenderLid --seed 0
```

已有仿真时直接使用该实例。需要固定起始状态时，先停止已有实例，再运行上面的命令。当前预设使用 RoboCasa365 `target` split，布局和样式均为 `6`。队友的记录没有保存任务名和种子，原始厨房的外观和初始底盘位置与本机预设有差异。每次实验会保存实际使用的 `task-info.json` 和 `machine.yaml`。

实时画面在 [OpenRUA 相机界面](http://127.0.0.1:8794/)。右侧下拉菜单可以切换左、右和腕部相机。若浏览器服务已停止，可在另一个终端启动它。

```bash
./openrua-sim mobile shell python3 scripts/openrua_camera_view.py
```

## 2. 采集双目点云并查看

```bash
./openrua-mobile-demo/reproduce.sh capture
./openrua-mobile-demo/reproduce.sh view
```

`capture` 收集同一仿真时间的左右 RGB、深度、CameraInfo 和 TF，生成 `world` 坐标系下的原始点云及掩码去机器人点云。两份 PLY 都生成 1 cm 体素版本，输入 PLY 的 SHA-256 会在处理前后核对。双目仅覆盖当前视野。

`view` 自动打开 RViz 并显示最新采集的去机器人点云。已预设 `world`、`/openrua/local_cloud`、RGB 颜色和观察位置，可用鼠标旋转视角。也可以运行 `./openrua-mobile-demo/reproduce.sh view /path/to/cloud.ply` 查看指定结果。

要看队友保存的原始厨房点云，可打开其去机器人、1 cm 体素版本。已用历史 PLY 重算降采样，原始版 `44,090` 点、去机器人版 `40,696` 点，两个输出的 SHA-256 均与历史文件一致。

```bash
./openrua-mobile-demo/reproduce.sh view \
  openrua-mobile-demo/observations/robot_mask_first/left_right_local_world_no_robot_voxel_1cm.ply
```

## 3. 复测底盘旋转

在单独终端执行。相机页面可以同时观察运动。

```bash
./openrua-mobile-demo/reproduce.sh motion
```

脚本先保存初始双目帧，再发布逐条零速指令，等待关节和夹爪稳定。刚启动时前 5 个样本只从漂移趋势判断中排除，所有样本都检查原有位移、角度、关节和力矩阈值。稳定后发送最多 60 个底盘控制周期，目标为逆时针 `5°`，最大角速度 `0.10 rad/s`，线速度设为零。每步使用同一仿真时刻的里程计、关节状态和腕部力矩决定是否继续。停止后保存双目帧，实际转角、平移和停止原因写入 `rotation.json`。如果旋转阶段未执行，查看 `zero_steps.json`。

历史实验用了同样的转角和指令上限，60 步实测旋转 `+1.251°`、平移 `4.643 mm`，触及步数上限。复现时应记录实测结果和停止原因。旋转脚本达到目标才返回 `0`，达到步数或其他停止条件时会返回非零。一次旋转实验之后可再次运行 `capture`，保存运动结束后的点云。 [历史底盘实验](observations/20261212T041955Z/README.md) · [历史配对指令实验](observations/20261212T043054Z/README.md)

本机从初始状态实测，零速阶段在 11 步后收敛。旋转在第 7 步因平移超过 5 mm 停止，实测 `+1.425°`、`5.197 mm`。运动后的去机器人点云有 `520,112` 点，1 cm 体素处理后为 `51,586` 点。

## 4. 核对输出

每次命令都打印 UTC 时间命名的运行目录，保存于 `.openrua/runs/mobile-demo/`。`latest` 指向最近一次完成的点云采集。

| 文件 | 应核对的内容 |
| --- | --- |
| `raw/metadata.json`、`filtered/metadata.json` | 左右相机的共同时间戳、内参、TF、深度有效值和掩码点数 |
| `*/voxel_1cm_metadata.json` | 体素尺寸 `0.01 m`、点数、输入和输出校验值 |
| `zero_steps.json` | 零速阶段的收敛状态和每步变化 |
| `rotation.json` | 实测角度、平移、停止原因和控制周期数 |

环境重建步骤见 [OpenRUA 本机仿真说明](../仿真启动.md)。

## 补采厨房其他区域

补采脚本使用现有 RoboCasa365 仿真的 `/cmd_vel` 和 `/odom`，沿通道去十个新位姿采集。开始前将底盘放在预设起点附近。脚本已按 `CloseBlenderLid`、种子 `0`、布局和样式 `6` 的厨房配置，路线在 MuJoCo 中做过静态碰撞检查。到站后发送零速并重新测量底盘位姿，再采集同步双目 RGB-D 和掩码。底盘转向时也通过里程计修正平移，低速命令用经实测能克服静摩擦的下限。

```bash
run="$PWD/openrua-mobile-demo/.openrua/runs/mobile-demo/$(date -u +%Y%m%dT%H%M%SZ)-scan"
./openrua-sim mobile shell python3 -u openrua-mobile-demo/scripts/scan_mobile_cloud.py \
  --output-dir "$run"
./openrua-sim mobile shell bash openrua-mobile-demo/scripts/view_local_cloud.sh \
  "$run/mobile_expanded_world_1cm.ply" 1 openrua-mobile-demo/mobile-scan.rviz /openrua/mobile_scan
```

`mobile_expanded_world_1cm.ply` 包含起点和新视角，`mobile_new_coverage_1cm.ply` 只包含起点点云未覆盖的体素。`scan.json` 保存每站实际位姿、时间戳和点数，`drive.jsonl` 保存逐步指令和反馈。停止的扫描可以在同一仿真实例中用原命令加 `--resume` 接续已经完成的站点。

本机补采完成十个新位姿，覆盖台面两端、水槽、灶台、冰箱一侧和中央通道地面。融合结果有 587,374 个 1 cm 体素，其中 535,788 个在起点点云之外。起点 PLY 的 SHA-256 与补采前最后一次采集完全一致。 [查看补采数据](observations/20261212T111022Z/README.md)

## OVI-MAP 离线输入

把已完成的双目扫描导出为 OVI-MAP 的 ScanNet 风格输入。每个站点导出左、右两帧；深度从米转换为毫米，机器人掩码处设为无效，位姿保存为 `world` 到相机光学坐标系的 4×4 矩阵。导出数据放在 `.openrua/ovimap/`，不提交到 Git。

```bash
cd ~/projects
./.venv/bin/python3 openrua-mobile-demo/scripts/export_ovimap_scannet.py \
  openrua-mobile-demo/.openrua/runs/mobile-demo/20261213T073540Z-scan \
  openrua-mobile-demo/.openrua/ovimap/20261213T073540Z-scan
```

这只完成 RGB-D、内参和位姿的格式适配。OVI-MAP 的完整运行还需要按其官方代码生成每帧实体分割掩码、构建其 ROS Noetic 后端并安装视觉模型。当前 22 帧适合先做离线接口验证；导航所需的占据地图和控制接口另行接入。

## 导航占据图初稿

用同一次扫描生成 `map.pgm` 和 `map.yaml`，将来可交给 ROS 2 Nav2 的地图服务。白色为观测到的地面，黑色为低处障碍，灰色为未知；预览图的蓝线是实测轨迹、红点是采集站点。地图坐标仍是仿真的 `world`，分辨率 5 cm。生成数据放在 `.openrua/navmap/`。

```bash
cd ~/projects
./.venv/bin/python3 openrua-mobile-demo/scripts/build_nav_occupancy.py \
  openrua-mobile-demo/.openrua/runs/mobile-demo/20261213T073540Z-scan \
  openrua-mobile-demo/.openrua/navmap/20261213T073540Z-scan
xdg-open openrua-mobile-demo/.openrua/navmap/20261213T073540Z-scan/preview.png
```

这张图只证明地图格式和已观测区域；没有机器人外形膨胀、动态障碍更新、路径规划或 `/cmd_vel` 导航控制。真正发导航目标前还需检查底盘尺寸、TF 与地图坐标、定位、代价地图和当前仿真的逐消息推进机制。

## 本机小语义地图实验

用轻量 YOLO-World 检测图像中的冰箱与盆栽，取检测框中央的近景有效深度估计世界坐标，同类、相距 0.5 m 内的观测合并为语义地标。初次运行会下载约 25 MB 的模型权重。此实验使用独立的 CPU 推理环境，不影响仿真。

首次创建环境（已在这台电脑完成）：

```bash
cd ~/projects
/usr/bin/python3 -m venv --system-site-packages openrua-mobile-demo/.venv-semantic
openrua-mobile-demo/.venv-semantic/bin/python -m pip install --no-cache-dir \
  'torch==2.7.1+cpu' 'torchvision==0.22.1+cpu' \
  --index-url https://download.pytorch.org/whl/cpu
openrua-mobile-demo/.venv-semantic/bin/python -m pip install --no-cache-dir \
  'numpy==1.26.4' 'opencv-python==4.11.0.86' 'ultralytics==8.4.236'
```

运行已有 22 帧扫描，不需要启动仿真：

```bash
cd ~/projects
out="openrua-mobile-demo/.openrua/semantic_map/$(date -u +%Y%m%dT%H%M%SZ)"
openrua-mobile-demo/.venv-semantic/bin/python \
  openrua-mobile-demo/scripts/build_small_semantic_map.py \
  --scene openrua-mobile-demo/.openrua/ovimap/20261213T073540Z-scan \
  --nav-map openrua-mobile-demo/.openrua/navmap/20261213T073540Z-scan \
  --output "$out"
xdg-open "$out/semantic_preview.png"
```

已验证结果在 `.openrua/semantic_map/demo-merged/`：22 帧得到 9 条检测观测，合并为盆栽（7 个视角）和冰箱（2 个视角）两个地标。`observations.json` 保存原始框和合并对象，`frames/` 保存检测图，`semantic_landmarks.ply` 保存三维标记，`semantic_preview.png` 是二维预览。

位置来自检测框中的可见表面，尚无实例掩码或物体完整三维外形。误检和遮挡仍可能影响结果；不能把地标点直接当作可通行的导航目标。此实验验证的是 OpenRUA RGB-D 到语义地标的流程，不是原版 OVI-MAP 复现。

## 2026-12-14：固定厨房地图与语义导航演示

已把 11 站、22 帧的历史扫描整理为[已验证厨房地图](.openrua/navmap/verified-kitchen-20261214/README.md)：5 cm 占据图、Omron 底盘实测覆盖区域、已走过的路点图，以及冰箱语义目标的观察站路线。盆栽和冰箱是已复核语义地标；额外类别在 `.openrua/semantic_map/candidates-20261214/`，其中存在误检，仅作候选。

在相同 `CloseBlenderLid` 第 0 个厨房场景中，`scripts/navigate_validated_route.py` 已沿历史路线闭环行驶到冰箱观察站，并保存到站左右 RGB-D 与检测结果。记录见 `observations/20261214-fridge-leg1/`、`observations/20261214-fridge-remaining/` 和 `observations/20261214-fridge-goal-camera/`。这完成了“查找冰箱、导航到观察位置、视觉确认”的第一个任务演示；机械臂抓放和原始 `CloseBlenderLid` 任务仍待实现。

## 2026-12-15｜冰箱开门演示与后续方向

- 目标是先建图，再用自然语言查找物体、导航、操作并验证。优先本机（RTX 5060 Laptop 8 GB），只安装必要依赖。用户曾在阿里云复现 OVI-MAP，本机尚未正式接入。展示偏好为约 30 秒、第三人称连续跟拍、短路线、可见语义目标与实际轨迹。
- 环境为 PandaOmron、RoboCasa365 本地资源、CloseBlenderLid 场景、任务编号和种子均为 0。开冰箱是自定义演示。先核实新会话的起始位姿和 RGB-D，不沿用旧端口或假设机器人还停在冰箱前。
- 原始运行记录在 `observations/fridge1215/`。沿扫描站点绕行约 6.89 米，机械臂长动作期间 ROS 相机缺中间帧。后续展示使用独立仿真短路线，底盘反馈控制行驶约 2.26 米，复用已规划的抓取与拉门轨迹，松爪后右门关节约 55.6°。记录了 1713 个状态，按状态重新渲染。
- [第三人称视频](observations/fridge1215/showcase/kitchen.mp4) · [语义回放](observations/fridge1215/showcase/semantic.mp4) · [预览图](observations/fridge1215/showcase/kitchen_sem.png)。同目录 all.json 保存阶段与底盘位姿，all.npy 保存仿真状态。文件依赖本机数据。
- 从本项目根目录运行 `../openrua-sim mobile shell python3 observations/fridge1215/showcase/reproduce.py` 重跑短路线。需要本机项目路径、缓存的 mobile 配置、场景资源、原始轨迹 JSON、MuJoCo、SciPy、Pillow 和 FFmpeg。脚本会覆盖展示目录中的状态和厨房视频，合并脚本只做过语法检查。语义视频另用 `.venv-semantic/bin/python observations/fridge1215/showcase/kitchen_sem.py /tmp/semantic-preview.mp4`，需要 OpenCV、SciPy、Pillow、Noto CJK 和原始地图数据。
- 当前语义回放叠加了 YOLO-World 建图时的冰箱和盆栽地标。短路线终点预设，尚无在线语义搜索或通用路径规划。下一步先做三维实例地图与文本查询，再从目标表面推算可通行且机械臂可达的停靠位，接入避障规划、到站 RGB-D 复核和在线抓取。期望展示彩色点云、实例框与标签、目标高亮、规划路径与实际轨迹。
