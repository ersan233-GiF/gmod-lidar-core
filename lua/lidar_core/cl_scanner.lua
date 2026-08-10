-- ============================================================
-- LIDAR Core v1 — 纯数据采集引擎
-- ============================================================
-- 设计原则：
--   1. 流体发射 — 按时间速率而非固定帧数分配射线
--   2. 斐波那契球面 — 全局均匀采样
--   3. 分层距离 — 近密远疏
--   4. 碰撞过滤 — 丢弃clip/playerclip/skybox/水/天空击中
--   5. 紧凑协议 — 空格分隔整数，节省70%带宽
--   6. 零渲染 — GMod内不绘制任何东西
--   7. 管道输出 — 写文件 → Python 实时尾随读取
-- ============================================================

local LIDAR = {}
LIDAR.PIPE_FILE    = "lidar_pipe.txt"
LIDAR.CMD_FILE     = "lidar_cmd.txt"       -- 命令文件 (浏览器→GMod)

-- 地图状态钩子: 检测地图切换
local lastMap = game.GetMap()
hook.Add("Think", "LIDAR_MapDetect", function()
    local curMap = game.GetMap()
    if curMap ~= lastMap then
        if LIDAR.active then flush_buffer(); LIDAR.active = false; hook.Remove("Think", "LIDAR_Think") end
        lastMap = curMap
        LIDAR.totalRays = 0; LIDAR.totalPoints = 0; LIDAR.totalSent = 0; LIDAR.globalIndex = 0
        if curMap ~= "menu" then chat.AddText(Color(100,255,100), "[LIDAR] 新地图: " .. curMap .. " — lidar_start 开始") end
    end
end)  -- 命名管道文件 (data/ 目录下)

-- 命令监视器: 读取 viewer 发来的控制指令
local cmdOffset = 0
hook.Add("Think", "LIDAR_CmdWatch", function()
    local f = file.Open(LIDAR.CMD_FILE, "rb", "DATA")
    if not f then cmdOffset = 0; return end
    f:Seek(cmdOffset)
    local txt = f:Read(f:Size() - cmdOffset)
    cmdOffset = f:Tell()
    f:Close()
    if not txt or txt == "" then return end
    local line = txt:match("([^\n]+)")
    if not line then return end
    -- 解析命令: set_ray_rate N
    local rate = line:match("set_ray_rate (%d+)")
    if rate then
        LIDAR.RAY_RATE = tonumber(rate)
        chat.AddText(Color(100,200,255), "[LIDAR] 射线速率调整为: " .. LIDAR.RAY_RATE .. "/s (来自浏览器)")
    end
    -- 清空已处理命令
    file.Write(LIDAR.CMD_FILE, "")
    cmdOffset = 0
end)
LIDAR.PIPE_MODE    = true             -- true=文件管道, false=HTTP
LIDAR.SERVER_URL   = "http://127.0.0.1:21384/points"
LIDAR.RAY_RATE     = 800000    -- 每秒射线数 (400K→800K, ×2)
LIDAR.MAX_PER_FRAME = 20000    -- 单帧上限 (10K→20K, ×2)
LIDAR.BATCH_SIZE   = 600       -- 批处理数 (400→600)
LIDAR.BURST_SECS   = 3         -- 爆发秒数 (2→3)
LIDAR.BURST_MULT   = 30        -- 爆发倍数 (20→30, 爆发=24M/s)
LIDAR.SPHERE_STRIDE = 50       -- 球面跨步 (100→50, 方向密度×2)
LIDAR.MAX_DIST     = 8192      -- 最大距离 (4096→8192, ×2视距)

-- ============================================================
-- 自适应密度采样 (概率连续版)
--   每个扇区维护浮点密度 d[s], 命中加权累加
-- 跳过概率: P_skip = d / (d + K)  K=1.5低阈值快速填充
-- 衰减: d *= 0.95  (半衰期~14秒)
local SECTOR_COUNT = 2048
local SECTOR_SIZE  = 1000000 / SECTOR_COUNT
local sectorDensity = {}  -- 浮点密度
local DENSITY_K = 1.5      -- 半衰阈值 (4→1.5, 降低跳过率)
for i = 0, SECTOR_COUNT - 1 do sectorDensity[i] = 0 end

local function sector_for_index(idx)
    return math.floor((idx % 1000000) / SECTOR_SIZE)
end

-- 命中加权: 近重远轻
local function sector_add_density(sector, dist)
    local w = (dist < 256) and 3 or (dist < 768) and 2 or 1
    sectorDensity[sector] = sectorDensity[sector] + w
end

-- 概率跳过: d/(d+K)  密度越高跳过概率越大
local function should_skip(sector)
    local d = sectorDensity[sector]
    if d <= 0 then return false end
    return math.random() < d / (d + DENSITY_K)
end

-- 每秒衰减全部扇区密度
local function decay_densities()
    for i = 0, SECTOR_COUNT - 1 do
        if sectorDensity[i] > 0.01 then
            sectorDensity[i] = sectorDensity[i] * 0.95
        else
            sectorDensity[i] = 0
        end
    end
end

LIDAR.GRID_CELL    = 6          -- 去重网格
LIDAR.JITTER_DEG   = 1.2        -- 射线抖动角度 (2.5→1.2, 更高精度)

-- 状态
LIDAR.active       = false
LIDAR.startTime    = 0         -- 启动时间戳（爆发模式用）
LIDAR.globalIndex  = 0         -- 斐波那契螺旋全局索引
LIDAR.lastTime     = 0
LIDAR.lastStatusTime = 0       -- 上次状态发送时间
LIDAR.lastPosTime  = 0         -- 上次位置心跳时间
LIDAR.raysThisSec  = 0         -- 本秒射线计数
LIDAR.ptsThisSec   = 0         -- 本秒点数计数
LIDAR.buffer       = {}       -- 待发送点缓冲区 {line, ...}
LIDAR.bufferCount  = 0
LIDAR.totalRays    = 0
LIDAR.totalPoints  = 0
LIDAR.totalSent    = 0

-- 距离分层权重: 4级幂律分布 (近重远轻)
-- 近50% | 中30% | 远15% | 超远5%
LIDAR.TIERS = {
    { maxDist = 256,  weight = 0.50 },  -- 近距超高分辨率
    { maxDist = 768,  weight = 0.30 },  -- 中距离
    { maxDist = 2048, weight = 0.15 },  -- 远距离
    { maxDist = 8192, weight = 0.05 },  -- 超远轮廓
}

-- ============================================================
-- 斐波那契球面采样 (无上限 + 代数优化版)
-- 消去 acos/sin(phi)/cos(phi) 三次三角调用
--   z = cos(phi) = 1 - 2*(i+0.5)/N   (直接代数)
--   sin_phi = √(1-z²)                (恒等式)
--   方向 = (sin_phi·cosθ, sin_phi·sinθ, z)
-- theta = 2π·φ·i, φ无理数⇒永不重复
-- ============================================================
local PI  = math.pi
local TWO_PI_PHI = 2 * PI * (1 + math.sqrt(5)) / 2  -- 2πφ 预计算
local SPHERE_N = 1000000
local TWO_OVER_N = 2 / SPHERE_N

local function ray_direction(index)
    local i = index % SPHERE_N
    local z = 1 - (i + 0.5) * TWO_OVER_N
    local sin_phi = math.sqrt(1 - z * z)
    local theta = TWO_PI_PHI * index
    return Vector(
        sin_phi * math.cos(theta),
        sin_phi * math.sin(theta),
        z
    )
end

-- 预计算随机数环 (避免每射线调用 math.random)
local JITTER_RING = {}
local JITTER_RING_SIZE = 1024
for i = 1, JITTER_RING_SIZE do
    JITTER_RING[i] = Vector(math.random() - 0.5, math.random() - 0.5, math.random() - 0.5)
end
local _jitIdx = 0
local _math_random = math.random  -- 本地化

local function jitter_dir(dir, deg)
    local s = 0.01745 * deg
    _jitIdx = (_jitIdx % JITTER_RING_SIZE) + 1
    return (dir + JITTER_RING[_jitIdx] * s):GetNormalized()
end

-- 距离分层: 直接分支 (去循环)
local function select_tier(index)
    local r = (index * 0.001) % 1
    if r < 0.60 then return 256
    elseif r < 0.85 then return 768
    else return 2048 end
end

-- ============================================================
-- 碰撞过滤 (优化版: 哈希查找代替 string.find)
-- ============================================================
local FILTER_TEX = {
    ["tools/toolsclip"] = true,
    ["tools/toolsplayerclip"] = true,
    ["tools/toolsskybox"] = true,
    ["tools/toolstrigger"] = true,
    ["tools/toolsnodraw"] = true,
    ["tools/toolsblack"] = true,
    ["tools/toolsinvisible"] = true,
    ["tools/toolsareaportal"] = true,
    ["tools/toolsoccluder"] = true,
    ["tools/toolshint"] = true,
    ["tools/toolsskip"] = true,
    ["tools/toolsfog"] = true,
}
local FILTER_CLASS = {
    ["func_areaportal"] = true,
    ["func_occluder"] = true,
    ["trigger_teleport"] = true,
    ["trigger_hurt"] = true,
}
local function should_filter(trace, ply)
    if not trace.Hit then return true end
    if trace.HitSky then return true end
    if trace.HitPos:Distance(ply:EyePos()) > LIDAR.MAX_DIST then return true end
    -- 哈希查找代替 string.find (O(1) vs O(n))
    if FILTER_TEX[trace.HitTexture or ""] then return true end
    local ent = trace.Entity
    if IsValid(ent) then
        local cls = ent:GetClass()
        if FILTER_CLASS[cls] then return true end
        -- 水实体: 只检查常见前缀
        if cls:find("water", 1, true) then return true end
    end
    return false
end

-- ============================================================
-- 紧凑格式编码 (手动拼接代替 string.format, ~3x 更快)
-- ============================================================
local function encode_point(hitpos, normal)
    return math.floor(hitpos.x * 10 + 0.5) .. " " ..
           math.floor(hitpos.y * 10 + 0.5) .. " " ..
           math.floor(hitpos.z * 10 + 0.5) .. " " ..
           math.floor(normal.x * 100 + 0.5) .. " " ..
           math.floor(normal.y * 100 + 0.5) .. " " ..
           math.floor(normal.z * 100 + 0.5)
end

-- ============================================================
-- 数据输出: 文件管道 (命名管道模式) 或 HTTP POST
-- ============================================================
-- 地图元数据: 探测边界并写入管道
-- ============================================================
local function emit_map_info()
    local minX, minY, minZ = math.huge, math.huge, math.huge
    local maxX, maxY, maxZ = -math.huge, -math.huge, -math.huge
    local count = 0
    -- 遍历prop实体估算地图空间范围
    for _, ent in ipairs(ents.FindByClass("prop_*")) do
        local p = ent:GetPos()
        minX = math.min(minX, p.x); maxX = math.max(maxX, p.x)
        minY = math.min(minY, p.y); maxY = math.max(maxY, p.y)
        minZ = math.min(minZ, p.z); maxZ = math.max(maxZ, p.z)
        count = count + 1
        if count > 2000 then break end
    end
    -- 也扫描world实体
    for _, ent in ipairs(ents.FindByClass("worldspawn")) do
        local p = ent:GetPos()
        minX = math.min(minX, p.x); maxX = math.max(maxX, p.x)
        minY = math.min(minY, p.y); maxY = math.max(maxY, p.y)
        minZ = math.min(minZ, p.z); maxZ = math.max(maxZ, p.z)
    end
    if count == 0 then minX,minY,minZ,maxX,maxY,maxZ = -8192,-8192,-1000,8192,8192,2000 end
    -- 找出生点作参照
    local spawns = ents.FindByClass("info_player_start")
    if #spawns == 0 then spawns = ents.FindByClass("info_player_terrorist") end
    if #spawns == 0 then spawns = ents.FindByClass("info_player_counterterrorist") end
    local sx, sy, sz = 0, 0, 0
    if #spawns > 0 then local sp = spawns[1]:GetPos(); sx, sy, sz = sp.x, sp.y, sp.z end
    -- 写入MAP_INFO帧
    local info = string.format("MAP_INFO %s %.0f %.0f %.0f %.0f %.0f %.0f %.0f %.0f %.0f",
        game.GetMap(), minX, minY, minZ, maxX, maxY, maxZ, sx, sy, sz)
    file.Append(LIDAR.PIPE_FILE, info .. "\n")
    chat.AddText(Color(100,200,255), string.format("[LIDAR] 地图: %s 范围 X[%.0f,%.0f] Y[%.0f,%.0f] Z[%.0f,%.0f]",
        game.GetMap(), minX, maxX, minY, maxY, minZ, maxZ))
end

-- ============================================================
local function flush_buffer()
    if LIDAR.bufferCount == 0 then return end

    local payload = table.concat(LIDAR.buffer, "\n")

    -- 添加头部: 时间戳, 玩家位置, 视角方向
    local ply = LocalPlayer()
    local pos = ply:GetPos()
    local ang = ply:EyeAngles()
    local header = string.format("%.3f %.1f %.1f %.1f %.1f %.1f",
        os.time(), pos.x, pos.y, pos.z, ang.yaw, ang.pitch)
    payload = header .. "\n" .. payload

    local count = LIDAR.bufferCount
    LIDAR.buffer = {}
    LIDAR.bufferCount = 0
    LIDAR.totalSent = LIDAR.totalSent + 1

    if LIDAR.PIPE_MODE then
        local ok, err = pcall(function()
            file.CreateDir("data")  -- 确保目录存在
            file.Append(LIDAR.PIPE_FILE, payload .. "\n--FRAME_END--\n")
        end)
        if LIDAR.totalSent <= 2 then
            if ok then
                chat.AddText(Color(100,255,100), "[LIDAR] ✓ 管道写入成功 (" .. count .. "点, 批#" .. LIDAR.totalSent .. ")")
            else
                chat.AddText(Color(255,100,100), "[LIDAR] ✗ 管道写入失败: " .. tostring(err))
            end
        end
    else
        -- HTTP 模式 (回退)
        http.Post(LIDAR.SERVER_URL, payload,
            function(body)
                if LIDAR.totalSent == 1 then
                    chat.AddText(Color(100,255,100), "[LIDAR] ✓ HTTP发送成功 (" .. count .. "点)")
                end
            end,
            function(err)
                if LIDAR.totalSent <= 2 then
                    chat.AddText(Color(255,100,100), "[LIDAR] ✗ HTTP失败: " .. tostring(err or "unknown"))
                end
            end,
            {
                headers = { ["Content-Type"] = "text/plain" },
                timeout = 3,
            }
        )
    end
end

-- ============================================================
-- 主循环: Think 钩子 — 流体发射引擎
-- ============================================================
local function think_tick()
    if not LIDAR.active then return end
    local ply = LocalPlayer()
    if not IsValid(ply) or not ply:Alive() then return end
    local now = SysTime()
    if LIDAR.lastTime == 0 then LIDAR.lastTime = now; return end

    -- 本地化高频字段 (避免表查找)
    local elapsed = now - LIDAR.lastTime
    LIDAR.lastTime = now
    local rate = LIDAR.RAY_RATE
    if (now - LIDAR.startTime) < LIDAR.BURST_SECS then rate = rate * LIDAR.BURST_MULT end
    local toEmit = math.floor(elapsed * rate + 0.5)
    if toEmit < 1 then return end
    if toEmit > LIDAR.MAX_PER_FRAME then toEmit = LIDAR.MAX_PER_FRAME end
    local maxDist = LIDAR.MAX_DIST
    local stride = LIDAR.SPHERE_STRIDE
    local jitterDeg = LIDAR.JITTER_DEG

    -- 诊断: 首次发射时报告
    if LIDAR.totalRays == 0 and toEmit > 0 then
        chat.AddText(Color(255,200,50), "[LIDAR] 首次发射: " .. toEmit .. " 射线/帧, 速率=" .. rate .. "/s")
    end

    local eyePos = ply:EyePos()
    local filterTable = { ply }

    -- 预计算分层距离 (4级幂律, 从LIDAR.TIERS提取)
    local tiers = LIDAR.TIERS
    local t1d, t1w = tiers[1].maxDist, tiers[1].weight
    local t2d, t2w = tiers[2].maxDist, tiers[2].weight
    local t3d, t3w = tiers[3].maxDist, tiers[3].weight
    local t4d       = tiers[4].maxDist
    local t1_thresh = t1w
    local t2_thresh = t1w + t2w
    local t3_thresh = t1w + t2w + t3w

    for i = 0, toEmit - 1 do
        local idx = LIDAR.globalIndex + i * stride

        -- 概率跳过: 扇区密度越高越可能跳过
        local sector = sector_for_index(idx)
        if (i % 15 == 0) or not should_skip(sector) then
            local dir = ray_direction(idx)
            dir = jitter_dir(dir, jitterDeg)
            local r = (idx * 0.001) % 1
            local dist = (r < t1_thresh) and t1d or
                         (r < t2_thresh) and t2d or
                         (r < t3_thresh) and t3d or t4d

            local endPos = eyePos + dir * dist

            local trace = util.TraceLine({
                start = eyePos, endpos = endPos,
                mask = MASK_SOLID_BRUSHONLY, filter = filterTable,
            })

            if trace and trace.Hit and not trace.HitSky and
               trace.HitPos:Distance(eyePos) <= maxDist and
               not FILTER_TEX[trace.HitTexture or ""] then
                local ent = trace.Entity
                local ok = true
                if IsValid(ent) then
                    local cls = ent:GetClass()
                    if FILTER_CLASS[cls] or cls:find("water", 1, true) then ok = false end
                end
                if ok then
                    sector_add_density(sector, trace.HitPos:Distance(eyePos))
                    local line = encode_point(trace.HitPos, trace.HitNormal)
                    LIDAR.bufferCount = LIDAR.bufferCount + 1
                    LIDAR.buffer[LIDAR.bufferCount] = line
                    LIDAR.totalPoints = LIDAR.totalPoints + 1
                    LIDAR.ptsThisSec = LIDAR.ptsThisSec + 1
                end
            end
        end

        LIDAR.globalIndex = LIDAR.globalIndex + 1
        LIDAR.totalRays = LIDAR.totalRays + 1
        LIDAR.raysThisSec = LIDAR.raysThisSec + 1
    end

    -- ═══ 位置心跳: 每50ms发送玩家坐标 (20Hz, pcall保护) ═══
    if now - LIDAR.lastPosTime >= 0.05 then
        pcall(function()
            local ppos = ply:GetPos()
            local pang = ply:EyeAngles()
            file.Append(LIDAR.PIPE_FILE, string.format("POS %.1f %.1f %.1f %.1f %.1f\n",
                ppos.x, ppos.y, ppos.z, pang.yaw, pang.pitch))
        end)
        LIDAR.lastPosTime = now
    end

    -- 每秒发送 STATUS 诊断帧 + 密度衰减
    if now - LIDAR.lastStatusTime >= 1.0 then
        decay_densities()
        local burst = (now - LIDAR.startTime) < LIDAR.BURST_SECS
        local pct = 0
        for i = 0, SECTOR_COUNT - 1 do
            if sectorDensity[i] >= DENSITY_K then pct = pct + 1 end
        end
        pct = math.floor(pct / SECTOR_COUNT * 100)
        local status = string.format("STATUS %s %s %d %d %d %d %d",
            tostring(LIDAR.active), tostring(burst),
            LIDAR.raysThisSec, LIDAR.ptsThisSec,
            LIDAR.totalRays, LIDAR.totalPoints, pct)
        file.Append(LIDAR.PIPE_FILE, status .. "\n")
        LIDAR.raysThisSec = 0
        LIDAR.ptsThisSec = 0
        LIDAR.lastStatusTime = now
    end

    if LIDAR.bufferCount >= LIDAR.BATCH_SIZE then flush_buffer() end
end

-- ============================================================
-- 停止时强制刷新
-- ============================================================
hook.Add("ShutDown", "LIDAR_Shutdown", function()
    if LIDAR.active then
        flush_buffer()
    end
end)

-- ============================================================
-- 控制台命令
-- ============================================================
local function start_scanner()
    if LIDAR.active then return end
    LIDAR.active = true
    LIDAR.startTime = SysTime()
    LIDAR.lastTime = SysTime()
    -- 重置扇区密度
    for i = 0, SECTOR_COUNT - 1 do sectorDensity[i] = 0 end
    emit_map_info()  -- 发送地图边界元数据
    hook.Add("Think", "LIDAR_Think", think_tick)
    local mode = LIDAR.PIPE_MODE and "文件管道 → data/" .. LIDAR.PIPE_FILE or "HTTP → " .. LIDAR.SERVER_URL
    chat.AddText(Color(0,255,100), "[LIDAR] ▸ 扫描已启动 → " .. mode)
    local burst = string.format("爆发: %dx速率 × %.0fs, 批次:%d点", LIDAR.BURST_MULT, LIDAR.BURST_SECS, LIDAR.BATCH_SIZE)
    chat.AddText(Color(255,200,50), "[LIDAR]   " .. burst)
    chat.AddText(Color(100,200,255), string.format(
        "[LIDAR]   流速: %d 射线/秒 | 距离: %d HU | 批处理: %d 点",
        LIDAR.RAY_RATE, LIDAR.MAX_DIST, LIDAR.BATCH_SIZE))
end

local function stop_scanner()
    if not LIDAR.active then return end
    flush_buffer()
    LIDAR.active = false
    hook.Remove("Think", "LIDAR_Think")
    chat.AddText(Color(255,150,50), string.format(
        "[LIDAR] ◼ 扫描已停止 | 总射线: %d | 总点: %d | 批次数: %d",
        LIDAR.totalRays, LIDAR.totalPoints, LIDAR.totalSent))
end

local function toggle_scanner()
    if LIDAR.active then stop_scanner() else start_scanner() end
end

local function show_status()
    if LIDAR.active then
        chat.AddText(Color(0,255,100), string.format(
            "[LIDAR] ● 运行中 | 射线: %d | 点: %d | 发送: %d批 | 流速: %d/s",
            LIDAR.totalRays, LIDAR.totalPoints, LIDAR.totalSent, LIDAR.RAY_RATE))
    else
        chat.AddText(Color(150,150,150), "[LIDAR] ○ 已停止")
    end
end

concommand.Add("lidar_mapinfo", function()
    local spawns = ents.FindByClass("info_player_start")
    if #spawns == 0 then spawns = ents.FindByClass("info_player_terrorist") end
    if #spawns == 0 then spawns = ents.FindByClass("info_player_counterterrorist") end
    
    chat.AddText(Color(0,255,200), "══════ 地图: " .. game.GetMap() .. " ══════")
    chat.AddText(Color(200,200,200), "出生点: " .. #spawns .. " 个")
    if #spawns > 0 then
        local s = spawns[1]:GetPos()
        chat.AddText(Color(100,255,200), string.format("首个出生点: (%.0f, %.0f, %.0f)", s.x, s.y, s.z))
    end
    
    -- 估算地图范围 (遍历所有prop实体)
    local minX, minY, minZ = math.huge, math.huge, math.huge
    local maxX, maxY, maxZ = -math.huge, -math.huge, -math.huge
    local count = 0
    for _, ent in ipairs(ents.FindByClass("prop_*")) do
        local p = ent:GetPos()
        minX = math.min(minX, p.x); maxX = math.max(maxX, p.x)
        minY = math.min(minY, p.y); maxY = math.max(maxY, p.y)
        minZ = math.min(minZ, p.z); maxZ = math.max(maxZ, p.z)
        count = count + 1
        if count > 2000 then break end
    end
    if count > 0 then
        chat.AddText(Color(200,200,200), string.format("实体范围 (抽样%d): X[%.0f, %.0f] Y[%.0f, %.0f] Z[%.0f, %.0f]",
            count, minX, maxX, minY, maxY, minZ, maxZ))
        chat.AddText(Color(200,200,200), string.format("跨度: ΔX=%.0f ΔY=%.0f ΔZ=%.0f",
            maxX-minX, maxY-minY, maxZ-minZ))
    end
    
    local ply = LocalPlayer()
    chat.AddText(Color(100,255,100), string.format("玩家: (%.0f, %.0f, %.0f)  视角: yaw=%.0f°",
        ply:GetPos().x, ply:GetPos().y, ply:GetPos().z, ply:EyeAngles().yaw))
    chat.AddText(Color(0,255,200), "══════════════════════════")
end)

concommand.Add("lidar_start",  start_scanner)
concommand.Add("lidar_stop",   stop_scanner)
concommand.Add("lidar_toggle", toggle_scanner)
concommand.Add("lidar_status", show_status)

-- 强制发送一次状态帧 (供诊断)
concommand.Add("lidar_emit_status", function()
    local now = SysTime()
    local burst = LIDAR.active and ((now - LIDAR.startTime) < LIDAR.BURST_SECS)
    local pct = 0
    for i = 0, SECTOR_COUNT - 1 do
        if sectorDensity[i] >= DENSITY_K then pct = pct + 1 end
    end
    pct = math.floor(pct / SECTOR_COUNT * 100)
    local status = string.format("STATUS %s %s %d %d %d %d %d",
        tostring(LIDAR.active), tostring(burst),
        LIDAR.raysThisSec, LIDAR.ptsThisSec,
        LIDAR.totalRays, LIDAR.totalPoints, pct)
    file.Append(LIDAR.PIPE_FILE, status .. "\n")
    chat.AddText(Color(100,200,255), "[LIDAR] STATUS 帧已发送")
end)

-- 诊断命令: 完整状态输出
concommand.Add("lidar_debug", function()
    chat.AddText(Color(0,255,200), "══════════ LIDAR DEBUG ══════════")
    chat.AddText(Color(200,200,200), string.format("active=%s  rays=%d  points=%d  sent=%d  buffer=%d",
        tostring(LIDAR.active), LIDAR.totalRays, LIDAR.totalPoints, LIDAR.totalSent, LIDAR.bufferCount))
    chat.AddText(Color(200,200,200), string.format("globalIndex=%d  startTime=%.1f  lastTime=%.1f",
        LIDAR.globalIndex, LIDAR.startTime, LIDAR.lastTime))
    chat.AddText(Color(200,200,200), string.format("pipe_mode=%s  file=%s  jitter=%.1f",
        tostring(LIDAR.PIPE_MODE), LIDAR.PIPE_FILE, LIDAR.JITTER_DEG or -1))
    if LIDAR.active then
        chat.AddText(Color(100,255,100), "● 扫描运行中")
    else
        chat.AddText(Color(255,150,50), "○ 扫描已停止")
    end
    chat.AddText(Color(0,255,200), "══════════════════════════════")
end)
concommand.Add("lidar_test_write", function()
    local test = string.format("%.3f %.1f %.1f %.1f %.1f %.1f\n1000 2000 500 0 100 0\n--FRAME_END--",
        os.time(), LocalPlayer():GetPos().x, LocalPlayer():GetPos().y, LocalPlayer():GetPos().z,
        LocalPlayer():EyeAngles().yaw, LocalPlayer():EyeAngles().pitch)
    local ok, err = pcall(function()
        file.CreateDir("data")
        file.Append("lidar_pipe.txt", test .. "\n")
    end)
    if ok then
        chat.AddText(Color(0,255,100), "[LIDAR] 测试写入成功 → data/lidar_pipe.txt")
    else
        chat.AddText(Color(255,100,100), "[LIDAR] 测试写入失败: " .. tostring(err))
    end
end)

-- ============================================================
-- 延迟欢迎信息
-- ============================================================
timer.Simple(2, function()
    chat.AddText(Color(100,200,255), "━━━━━━━━━━━━━━━━━━━━━━━━━")
    chat.AddText(Color(0,255,100),   "  LIDAR Core v1 — 点云采集引擎")
    chat.AddText(Color(200,200,200), "  命令: lidar_start / lidar_stop / lidar_toggle / lidar_status")
    chat.AddText(Color(200,200,200), "  配合 lidar_server 和 viewer.html 使用")
    chat.AddText(Color(100,200,255), "━━━━━━━━━━━━━━━━━━━━━━━━━")
end)
