# G2 三房间送书演示

在此目录运行，使用上级 val-96 场景资源与本机 Python 虚拟环境。

- `code --reuse-window G2_three_rooms.mp4` 打开 1080p 视频。标注了每段播放倍率。
- `../../.venv/bin/python record.py` 在独立 MuJoCo 中从头运行，写入 mission.npy。
- `../../.venv/bin/python validate.py` 检查采样帧下的机器人凸包、书本和环境碰撞体。接触夹持允许少量重叠。
- `MUJOCO_GL=egl ../../.venv/bin/python film.py` 根据轨迹重新渲染，依赖 FFmpeg、libx264 和 Noto Sans CJK 字体。

起点在北卧室床边，两个卧室门已开，卫生间双门初始角度为 1.47 rad。用场景标签和支撑关系选择客厅餐桌的 Book_6，经固定途经点和位姿反馈行驶。前置相机绿色框使用 MuJoCo 实例分割，在回放渲染时计算。取书采用双臂配合，携书前往东卧室 Dresser_80。落点和运动为本场景调整。此演示不经过 OpenRUA、OVI-MAP 或视觉检测网络。

本次记录从北卧室运行至东卧室柜前，保存 MuJoCo 完整积分状态，再从该状态继续放书，无手动物体位姿修正。record.py 支持整段一次重跑。轨迹采样间隔约 24–48 ms，渲染时插值。碰撞体使用原场景简化几何，检查不保证每个时间点所有网格零相交。
