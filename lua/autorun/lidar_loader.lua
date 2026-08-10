-- LIDAR Core v1 — autorun loader
-- 纯数据采集引擎：隐形球面射线扫描，无游戏内渲染
-- 配合 lidar_server (Python) + viewer.html (Three.js) 使用

if SERVER then
    AddCSLuaFile("lidar_core/cl_scanner.lua")
    print("[LIDAR Core] Server: AddCSLuaFile sent")
else
    include("lidar_core/cl_scanner.lua")
    print("[LIDAR Core] Client: scanner loaded — 输入 lidar_start / lidar_stop / lidar_toggle")
end
