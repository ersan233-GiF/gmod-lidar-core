# LIDAR Core — 架构说明

## 数据流
```
GMod 射线采集 → 碰撞过滤 → 紧凑编码 → 管道/HTTP → lidar_server → 浏览器 3D 渲染
```

## 文件结构
```
lidar_core/
├── addon.json                    # GMod 插件元数据（ServerContent）
└── lua/
    ├── autorun/lidar_loader.lua  # 加载器：SERVER 端 AddCSLuaFile，CLIENT 端 include
    └── lidar_core/cl_scanner.lua # 采集引擎（客户端运行）
```

## 命令
- `lidar_start` / `lidar_stop` / `lidar_toggle`（客户端控制台）

## 输出文件（data/ 目录，运行时生成）
- `lidar_pipe.txt` — 点云数据（空格分隔整数，紧凑协议）
- `lidar_cmd.txt` — 控制指令（浏览器 → GMod）

## 依赖
- 外部：`gmod-lidar-server`（Python 中继 + viewer.html 可视化）
- HTTP 端点默认 `http://127.0.0.1:21384/points`
