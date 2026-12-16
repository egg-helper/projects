# 厨房地图与冰箱导航演示（2026-12-14）

这份地图复用 `20261213T073540Z-scan` 的 11 个站点、22 帧双目 RGB-D 和 2,774 个控制周期。今天启动的 `CloseBlenderLid` 第 0 个场景的起始左相机与该扫描的起始帧尺寸相同，约 96% 的通道像素差小于 10；起始里程计也与历史值相差约 0.05 毫米。

## 地图内容

- `map.pgm`、`map.yaml`：`world` 坐标系的 5 cm 占据栅格，100×102 格。地面已知可通行 5,344 格，低处障碍 723 格，未知 4,133 格。未知格主要在未扫描的边界与房间外，保留为未知。
- `summary.json`：来源与底盘几何。Omron 碰撞箱相对底盘坐标的范围为 X `[-0.55, 0.15] m`、Y `[-0.25, 0.25] m`。使用 2,785 个实际底盘位姿的覆盖区域，修正原地图中 25 个误标障碍格；未覆盖区域不被改为可通行。
- `route_graph.json`：每个站点的实测位置、相邻站之间的实测轨迹和语义目标观察站。边是历史走通过的**正向**路线。
- `plan_refrigerator.json`：从 `baseline` 到 `east_fridge` 的路线，历史实测路径约 6.89 米。冰箱的三维点是可见表面位置，导航目标是拍到冰箱的站点，绝不能把表面点当底盘目标。
- `preview.png`：白色已知可通行、黑色障碍、灰色未知；蓝线是历史轨迹，红点是站点，紫色是语义地标。

语义基线在 `../../semantic_map/demo-merged/`：盆栽有 7 个视角，冰箱有 2 个视角。`../../semantic_map/candidates-20261214/` 扩展了微波炉、烤箱等候选；其中“烤箱”也框到了洗碗机，“水槽”只有一次低置信度观测，所以它们尚未作为可靠导航目标。

## 已执行的演示

使用 `scripts/navigate_validated_route.py` 从起点分站闭环行驶到 `east_fridge`。起点坐标 `(0.79385, -2.15332)`，到站坐标约 `(2.7008, -3.1268)`，每站读取里程计并发送零速。记录在 `observations/20261214-fridge-leg1/` 和 `observations/20261214-fridge-remaining/`。到站后同步采集的左右 RGB-D 在 `observations/20261214-fridge-goal-camera/`；同一 YOLO-World 模型在左右画面分别检出冰箱，置信度 0.7173 和 0.4013。

这证明了在**固定厨房场景**中从语义标签选观察站、沿实测路线导航、再用视觉确认目标的闭环。当前没有任意目标路径规划、在线障碍更新、Nav2 局部控制或机械臂任务成功判定；`CloseBlenderLid` 的抓取和盖盖子尚未执行。

## 重建地图包

从项目根目录运行，使用已存在的 CPU 语义环境：

```bash
.venv-semantic/bin/python scripts/build_verified_kitchen_map.py \
  --scan .openrua/runs/mobile-demo/20261213T073540Z-scan \
  --nav-map .openrua/navmap/20261213T073540Z-scan \
  --semantic .openrua/semantic_map/demo-merged/observations.json \
  --base-xml ../.cache/openrua/src/robosuite-5ce6643f3092639d08f7b0f90ed1c6a84f50552c/robosuite/models/assets/bases/omron_mobile_base.xml \
  --output .openrua/navmap/verified-kitchen-new \
  --target refrigerator
```

输出目录必须尚不存在。导航脚本要求在同一仿真场景的历史站点附近启动；实际执行前仍需确认场景、相机和起始位姿。
