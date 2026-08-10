# LIDAR Core — 点云采集引擎

> 状态: **半成品 / 开发中** · 版本 v1

隐形球面 LIDAR 传感器，用于采集 GMod 场景碰撞几何点云。**无游戏内渲染，纯数据输出**。

## 设计原则
1. 流体发射 — 按时间速率而非固定帧数分配射线
2. 斐波那契球面 — 全局均匀采样
3. 分层距离 — 近密远疏
4. 碰撞过滤 — 丢弃 clip/playerclip/skybox/水/天空
5. 紧凑协议 — 空格分隔整数，节省 70% 带宽
6. 零渲染 — GMod 内不绘制任何东西
7. 管道输出 — 写文件 → Python 实时尾随读取

## 安装
将 `lidar_core` 文件夹放入 `garrysmod/addons/`。

## 使用
- 客户端控制台: `lidar_start` / `lidar_stop` / `lidar_toggle`
- 输出文件: `data/lidar_pipe.txt`（点云数据）
- 命令文件: `data/lidar_cmd.txt`（浏览器 → GMod，支持 `set_ray_rate N`）

## 依赖
- 外部 `lidar_server` (Python) 读取管道数据
- `viewer.html` (Three.js) 实时可视化
- 默认 HTTP 端点: `http://127.0.0.1:21384/points`（`LIDAR.PIPE_MODE=true` 时为文件管道模式）

## 参数（见 `cl_scanner.lua`）
| 参数 | 值 | 说明 |
|------|-----|------|
| RAY_RATE | 800000 | 每秒射线数 |
| MAX_PER_FRAME | 20000 | 单帧上限 |
| MAX_DIST | 8192 | 最大距离 |
| SPHERE_STRIDE | 50 | 球面跨步（方向密度）|
| BURST_SECS / BURST_MULT | 3 / 30 | 爆发模式 |
