# LIDAR Core — 开发心得与经验

> 版本 v1 · 采集引擎 · 配套 `gmod-lidar-server` 显示端

## 项目定位
隐形球面 LIDAR 传感器，为外部 AI/建图系统提供 GMod 场景的**纯数据点云**。全程无游戏内渲染，仅输出数据。

## 核心技术要点
- **斐波那契球面采样**：`SPHERE_STRIDE` 控制方向密度（100→50 时密度×2）。相比均匀网格，能保证任意时刻采样点全局均匀分布。
- **流体发射**：按时间速率分配射线（`RAY_RATE=800000/s`）而非固定帧数，保证不同帧率下吞吐稳定。
- **分层距离加权**：近处（<256）权重 3、中距（<768）权重 2、远处权重 1，配合自适应密度表（`sectorDensity`）让重复区域自动降低采样率（`P_skip = d/(d+K)`）。
- **碰撞过滤**：丢弃 clip/playerclip/skybox/水/天空，只保留有效几何。
- **紧凑协议**：空格分隔整数，节省 ~70% 带宽。

## 关键参数（cl_scanner.lua 顶部）
| 参数 | 值 | 调优说明 |
|------|-----|---------|
| `RAY_RATE` | 800000/s | 每秒射线数，越高越密但吃 CPU |
| `MAX_PER_FRAME` | 20000 | 单帧上限，防止掉帧 |
| `MAX_DIST` | 8192 | 视距，越大扫得越远但穿透开销大 |
| `BURST_SECS/MULT` | 3s / 30x | 爆发模式：短时 24M/s 快速填充空旷区域 |
| `SPHERE_STRIDE` | 50 | 方向密度 |

## 踩过的坑
1. **地图切换**：切图后 `flush_buffer()` + 重置所有计数，否则旧地图数据串到新图。用 `Think` 钩子轮询 `game.GetMap()` 检测。
2. **管道模式 vs HTTP**：`LIDAR.PIPE_MODE=true` 走文件管道（写 `data/lidar_pipe.txt`，Python 尾随读取）；HTTP 模式 `POST http://127.0.0.1:21384/points`。文件管道更适合高吞吐、无网络抖动。
3. **命令回环**：浏览器通过 `data/lidar_cmd.txt` 下发控制（如 `set_ray_rate N`），GMod 用 `Think` 轮询文件偏移读取，处理完清空文件，避免命令累积。
4. **性能**：`MAX_PER_FRAME` 必须限制，否则一帧射太多会明显掉帧；爆发模式用 `BURST_SECS` 限时避免长期满载。

## 下一步规划
- [ ] 与 `gmod-lidar-server` 联调（WebSocket 实时推送，替代文件管道）
- [ ] 可配置的 ROI（感兴趣区域）扫描
- [ ] 多相机同步 + 时间戳对齐（配合数据采集）

## 关联仓库
- `gmod-lidar-server` — 显示端（server.py + viewer.html）
- `gmod-data-crawler` — 运动数据采集（可与点云叠加）
