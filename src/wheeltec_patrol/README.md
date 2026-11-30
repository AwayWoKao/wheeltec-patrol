# wheeltec_patrol

地图停车点编辑器、Nav2 巡逻调度节点。

## 安全边界

- 默认只监听 127.0.0.1:8080；绑定局域网地址时必须设置至少 16 字符的 Web Token。
- Web 与 BLE 密钥只从环境变量读取，不注册为 ROS 参数。
- 停车点必须位于所选地图的自由栅格内，并按 robot_radius_m 检查安全净空。
- 网页“取消任务”不是硬件急停，真实测试必须保留实体急停手段。
- BLE 默认关闭；当前阶段优先使用同一局域网内的 HTTP 控制。
- 工位端（默认首页 `/`）只能访问 `/api/my/*`，且工位身份一律取自服务端会话，
  客户端传入的 station_id 不被采信；工位密码只保存 PBKDF2 哈希。

## 构建与测试

~~~bash
cd /home/gdut/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select wheeltec_patrol
colcon test --packages-select wheeltec_patrol --event-handlers console_direct+
source install/setup.bash
~~~

不依赖 ROS 的快速自检（工位功能，本机与树莓派都能跑）：

~~~bash
python3 tools/station_selfcheck.py
~~~

> `tools/patrol_selfcheck.py` 是早期脚本，其中的 `wheeltec_patrol.protocol`
> 已随 BLE 协议重写移除，请以 `station_selfcheck.py` 与 `colcon test` 为准。

## 局域网启动

先在一个终端启动导航：

~~~bash
source /opt/ros/jazzy/setup.bash
source /home/gdut/ros2_ws/install/setup.bash
ros2 launch wheeltec_nav2 wheeltec_nav2.launch.py \
  map:=/home/gdut/ros2_ws/maps/my_map.yaml
~~~

另开终端读取控制令牌并启动巡逻网站。使用交互式输入可以避免令牌进入 shell 历史：

~~~bash
source /opt/ros/jazzy/setup.bash
source /home/gdut/ros2_ws/install/setup.bash
read -rsp 'Web token: ' WHEELTEC_PATROL_WEB_TOKEN; echo
export WHEELTEC_PATROL_WEB_TOKEN
ros2 launch wheeltec_patrol patrol.launch.py \
  web_host:=0.0.0.0 web_port:=8080 enable_ble:=false
~~~

电脑与树莓派位于同一局域网时访问：

~~~text
http://192.168.1.101:8080/
~~~

网页首次访问 API 时会要求输入同一个 Web Token。令牌仅保存在当前浏览器标签页的 sessionStorage 中。

## 使用顺序

1. 在 RViz 中确认 AMCL 初始位姿、TF 和 Nav2 正常。
2. 打开网页，选择 my_map，点击地图添加停车点。
3. 调整顺序、朝向和停留时间并保存路线。
4. 第一次真车测试只设置一个短距离停车点，现场确认安全后再点击开始。

## 地图一致性（选图 = 决定导航栈加载哪张图）

**「导航栈加载哪张地图」只有一处真相**：`~/.config/wheeltec_stack.env` 里的
`ACTIVE_MAP`。链路是：

```
网页下拉框选图 → POST /api/stack/start {mode:navigation, map:<id>}
  → StackManager._write_env() 原子写入 ACTIVE_MAP（并校验 maps/<id>.yaml 存在）
  → systemctl --user start/restart wheeltec-navigation.service
  → 单元 EnvironmentFile 读取它，ExecStart 里 map:=$ACTIVE_MAP.yaml
  → patrol 节点读同一个文件对齐 _active_map_id（每 5 秒，外加变更时立即同步）
```

几条必须知道的规则（2026-09-28 加固）：

- **网页默认选中的就是栈正在用的那张图**（而不是地图列表第一张）。列表按文件名排序，
  列表第一张未必是栈加载的那张；选错会让画布的坐标与导航地图错位。
  两者不一致时网页会弹一次提醒。
- **换图时若导航栈已在运行，会 `systemctl restart`**（不是 `start`）——`start` 对已活动
  单元是空操作，会出现"env 已改、栈仍加载旧图"的分歧。
- **有任务在进行中（巡逻任务或工位叫车作业）时，拒绝切换/启动导航栈**，避免"任务拿着
  旧图坐标在跑、栈已换新图"这种最危险的不一致。地图没变时不会无谓重启（AMCL 免于重新收敛）。
- 任务下发时严格校验：`mission.map_id` 必须等于当前 `ACTIVE_MAP`，否则拒绝（不会静默按错图执行）。
- 手工 `ros2 launch` 起的栈也会被 watchdog 接管（心跳停摆自动重启）。

## 初始位姿设置（2D Pose Estimate）

网页提供类似 RViz2 的「初始位姿」功能，用于首次定位或重定位。

### 操作流程

1. 在侧边栏「地图工具」中点击「初始位姿」切换模式。
2. **按下**地图上的目标位置（确定 x/y 坐标），地图上出现蓝色圆点。
3. **拖动**确定朝向（从圆心向外拉出蓝色箭头）。
4. 松开后，侧边栏「设置初始位姿」面板显示坐标和朝向角度。
5. 点击 **「发送初始位姿」** 按钮提交。可随时点 **「取消」** 放弃当前设置。

> 注意：发送成功仅表示 `/initialpose` 消息已发出。AMCL 收到后才会对粒子滤波器做重采样，网页的 AMCL 状态需要等到真实 `/amcl_pose` 消息到达后才从 `disconnected` 变为 `online`。

### AMCL 三种状态

| 状态 | 含义 | 条件 |
|---|---|---|
| `disconnected` | 从未收到 `/amcl_pose` | `_last_amcl_monotonic` 为 `None` |
| `online` | 正在接收定位信息 | 最新 `/amcl_pose` 在最近 3 秒内 |
| `stale` | 定位数据过期 | 最新 `/amcl_pose` 超过 3 秒前收到 |

新鲜度使用 `time.monotonic()` 而非 ROS 时钟，确保 `use_sim_time` 暂停时也会进入 stale。

### API

```http
POST /api/localization/initial-pose
Authorization: Bearer <token>
Content-Type: application/json

{"x": 1.0, "y": 2.0, "yaw": 0.785}

→ {"ok": true, "x": 1.0, "y": 2.0, "yaw": 0.785}
```

- `x`/`y`/`yaw` 必须为有限数值；bool、字符串、NaN、Infinity 被拒绝。
- `yaw` 会自动归一化到 [-π, π]。
- 消息通过 ROS 命令队列在 `_tick` 线程发布到 `/initialpose`，协方差使用 RViz2 常用初值。
- 发布成功不代表定位成功，须等待 AMCL 实际回传 `/amcl_pose`。

### 轮询开销

前端每秒仅一次 `GET /api/state` 轮询（约 0.5 KB 响应），不引入 WebSocket、视频流或高频订阅。

## 工位叫车（按工位计数触发导航）

同一个网站、同一个后端进程，按角色分成两个前端页面：

| 角色 | 入口 | 鉴权方式 | 权限范围 |
|---|---|---|---|
| **工位（默认首页）** | `/`（`/station` 等价） | 工位账号 + 密码 → 会话 token | 仅 `/api/my/*`，工位 ID 取自会话 |
| 管理员 | `/admin` | `WHEELTEC_PATROL_WEB_TOKEN`（Bearer） | 全部接口 |

现场人员打开网站直接落在工位界面；管理端单独放在 `/admin`，由工位页面上的
「管理员入口」进入。两者是同一个后端进程、同一份状态，仅前端页面与接口权限不同。

**为什么是一个后端而不是两个网站**：小车只有一个 `NavigateToPose` action client，
巡逻任务与工位叫车是两个调度源抢同一个物理资源，必须由唯一的权威调度器仲裁。
分两个进程会带来状态分裂，因此前端按角色分开、后端保持单一。

### 关系模型

~~~text
工位 ──< 物品（每个物品独立计数与阈值）
工位 >──< 停车点        station.point_ids
物品 ──> 停车点（可选） item.point_id
~~~

- 一个工位通常绑定一个停车点；同一工位的不同物品也可以各自指定停车点。
- **多个工位可以共用同一个停车点**：后到的同点请求并入同一次行程，
  参与该次行程的工位各自点一次「已完成」，全部确认后小车才离开。

### 触发规则

- 任一物品 `count >= threshold`（该物品 `threshold > 0`），或
- 工位总计数 `>= station.threshold`（`threshold > 0`）。
- `mode = auto`：达到阈值立即排队叫车（受 `cooldown_seconds` 冷却约束）；
  `mode = manual`：只做显性提示，由工位人员点「呼叫小车」。
- 同一工位已有进行中的叫车作业时不会重复触发。

### 作业生命周期

```text
计数达阈值 → 作业排队(queued) → 小车前往(navigating)
          → 到站保持(arrived, 等待工位确认) → 确认完成(done, 计数清零)
```

到站保持复用 `PatrolRuntime` 的 `await_ack`：任务以 `runtime.start(mission, await_ack=True)`
提交，到达后运行时进入 `holding` 状态，不会按停留时间自动离开，直到
`runtime.complete_hold()`（工位点「已完成」或管理员「强制完成」）被调用。

**到站保持超时**（`station_hold_timeout_seconds`，默认 900 秒）：超过这个时间仍没有
任何工位确认，小车会被放行、作业置为 `aborted` 并写明「等待工位确认超时」。
**计数不清零**（货可能没被取走），工位随后可以重新叫车。设为 `0` 表示不超时（旧行为，
不推荐：一个没人确认的作业会永久占住小车、堵死整条队列）。

叫车任务与巡逻任务共用同一条**先到先得**队列，不打断正在执行的任务。

**撤回的两种语义**（2026-09-28 修正）：
- **工位端撤回**：仅对"尚未派发"的作业可用（界面也只在这种情况下给出按钮）。
  已提交但还在排队的，会真的从运行时队列里摘除（`runtime.drop_queued`）；
  小车**已在途中**时只提示「无法撤回」并保留作业为进行中 —— 不能把作业置为终态，
  否则车到站后会停在点上等确认，而确认入口只认非终态作业，队列会被永久堵死。
- **管理端取消**（`/api/station/jobs/cancel`）：车已上路时会**连导航一起撤掉**
  （`runtime.cancel()`，同时解除到站保持），因此它也是"车卡在点上"的逃生口。

作业被中止或失败后（例如管理员取消了导航任务、Nav2 拒绝目标），自动模式有
`RETRY_GUARD_SECONDS = 20` 秒的重试保护窗口：窗口内不再自动重发，避免导航反复
失败时刷屏；工位端此时显示「已达到数量 / 待呼叫」，操作员可手动点「呼叫小车」
立即重试。窗口过后自动模式会自行重试。

### 接口

| 方法 | 路径 | 角色 | 说明 |
|---|---|---|---|
| POST | `/api/login` | 公开 | 工位登录，返回会话 token；受限流保护（429 + Retry-After） |
| GET | `/api/auth/events` | 管理员 | 登录审计事件 + 当前锁定列表 + 密码策略 |
| POST | `/api/auth/unlock` | 管理员 | 解除登录锁定（`{username}` / `{ip}` / 空对象=全部） |
| POST | `/api/logout` | 工位 | 注销当前会话 |
| GET | `/api/my/state` | 工位 | 本工位物品/计数/阶段/作业状态 |
| POST | `/api/my/count` | 工位 | `{item_id, delta}` 计数加减 |
| POST | `/api/my/count/set` | 工位 | `{item_id, count}` 直接设值 |
| POST | `/api/my/reset` | 工位 | 清零本工位全部计数 |
| POST | `/api/my/mode` | 工位 | `{mode}` 切换自动/手动 |
| POST | `/api/my/request` | 工位 | 呼叫小车（可带 `point_id`） |
| POST | `/api/my/cancel` | 工位 | 撤回尚未出发的请求 |
| POST | `/api/my/ack` | 工位 | 点「已完成」 |
| GET | `/api/stations` | 管理员 | 工位配置 + 作业列表 + 可选停车点 |
| PUT | `/api/stations` | 管理员 | 整体覆盖工位配置（不带 password 则保留原哈希） |
| POST | `/api/stations/password` | 管理员 | 单独重设某工位密码 |
| POST | `/api/station/jobs/complete` | 管理员 | 强制完成某作业 |
| POST | `/api/station/jobs/cancel` | 管理员 | 取消某作业 |

### 登录安全

**密码策略**（`auth.validate_password`）

- 最短 **8** 位（`MIN_PASSWORD_LENGTH`），最长 128 位
- 不能与账号相同（忽略大小写）
- 拒绝少量典型弱密码（`password`、`12345678`、`wheeltec` 等）
- 只在**设置新密码**时校验；已存在的密码哈希不受影响

**登录限流**（`auth.LoginThrottle`）

| 维度 | 阈值 | 说明 |
|---|---|---|
| 账号 | 连续失败 5 次 | 挡住针对某个工位的定向爆破 |
| 来源 IP | 连续失败 20 次 | 挡住用一个 IP 撒网撞多个账号（阈值更高，减少误伤） |

锁定时长从 5 分钟起**指数退避**（5 → 10 → 20 → …），上限 1 小时；登录成功立即
清零。失败计数超过 15 分钟没有新失败会自动衰减归零。锁定期间登录返回
**HTTP 429** 并带 `Retry-After` 头。

> 管理员走的是 Bearer 令牌而不是登录接口，因此加锁定**不会把管理员锁在控制台外面**。

**审计**

登录成功 / 失败 / 锁定 / 解锁都会：

1. 写入服务日志（`~/ros2_ws/log/patrol_web.log`，含账号与来源 IP）：
   ```text
   auth failure user=oKaShi ip=192.168.1.55 账号或密码错误（连续失败 3 次）
   auth locked  user=oKaShi ip=192.168.1.55 连续失败 5 次，锁定 300 秒
   ```
2. 存入内存事件环形缓冲（最近 100 条），管理端控制台「登录安全」面板直接可见，
   也可以在锁定后一键解锁。

限流的来源 IP 取 TCP 对端地址，**不采信 `X-Forwarded-For`**（本项目没有反向代理，
采信它等于允许伪造来源）。

### 相关文件

| 文件 | 职责 |
|---|---|
| `wheeltec_patrol/stations.py` | 工位/物品/计数数据模型与持久化（`stations.json`，原子写） |
| `wheeltec_patrol/auth.py` | 密码哈希（PBKDF2-HMAC-SHA256 + 随机盐）与会话表 |
| `wheeltec_patrol/station_scheduler.py` | 叫车作业队列、合并、到站确认、收尾清零 |
| `wheeltec_patrol/web_server.py` | 角色鉴权与路由（管理端 / 工位端） |
| `web/station.html` `station.js` `station.css` | 工位端页面（手机/平板友好） |

工位配置默认存放于 `<maps_directory>/stations.json`，可用 ROS 参数
`stations_file` 覆盖。计数写入该文件，服务重启后计数不丢。

## 定位体检与全局重定位

### 为什么需要

AMCL 是局部贝叶斯滤波器：粒子云只在给定初始位姿附近搜索，**不会怀疑自己**；
而 `likelihood_field` 模型在重复结构（走廊、相似工位）里，错误位姿也能拿到不低的
似然，于是滤波器会"自信地收敛到错误位置"。

更关键的是，本项目的 AMCL 配置里 `recovery_alpha_slow/fast = 0.0`，
这会**彻底关闭** AMCL 内置的随机粒子注入（`w_diff = 1 - w_fast/w_slow ≡ 0`），
也就是说它连"我可能丢了，撒粒子找找"这个机制都没有。

因此这里采用**检测与恢复分离**的设计：

- **检测**：外部体检，不依赖 AMCL 的内部信心
- **恢复**：显式全局重定位，只在车停稳时由人触发，绝不在导航途中自动发生

### 两个判据

| 判据 | 方法 | 性质 |
|---|---|---|
| **硬判据** | 位姿是否落在障碍物里（半径 `pose_clearance_m`） | 命中即 `wrong`，**一定错** |
| **软判据** | 激光束端点按当前位姿投到地图，统计落在障碍物上的比例 | `good` / `weak` / `lost` |

端点落在地图外的光束不计入命中率分母（它们大多在"看"地图没覆盖的区域），
但会单独统计；有效光束不足时判为 `unknown`。

### 关于雷达视场角（重要）

**代码不假设雷达是 360°，也不相信 LaserScan 自己声明的范围。**

本车的实测配置（`turn_on_wheeltec_robot/config/wheeltec_param.yaml`）：

~~~yaml
lidar_type: ls_M10_uart
x10:
  angle_disable_min: [9000]    # 90.00°
  angle_disable_max: [27000]   # 270.00°
~~~

按驱动文档的约定，`min=9000 / max=27000` 表示**裁掉 90°~270°**，也就是
**实际只剩一半（≈180°）可用**。

更麻烦的是：lslidar X10 驱动在裁剪时，被裁掉的角度段填成
`INITIAL_RANGE = infinity`，但 `angle_min/angle_max` 仍然写死 `±π`。
**所以"消息声明的视场角"永远是 360°，不能拿它当真实视场角。**

因此体检是按**真的有回波的光束**实测覆盖的，并同时报两个数：

| 字段 | 含义 |
|---|---|
| `scan.declared_fov_deg` | 消息声明的范围（本车恒为约 360°） |
| `scan.covered_deg` | **实测**有效回波覆盖的角度（按 10° 扇区统计） |
| `scan.valid` / `scan.sampled` | 有效光束数 / 本次参与统计的光束数 |
| `scan.sector_flags` | 36 个 10° 扇区各自有没有有效回波 |

管理端界面直接显示：`实测覆盖 180° · 有效 250/500 条（每 4 条取 1）· 驱动声明 360°，说明有角度裁剪`。

视场角带来的两个实际影响：

1. **单帧只能看到一部分环境** → 重新定位时让小车**原地慢转一圈**、过程中反复
   「强制更新」，比只看一帧可靠得多。对本车来说这不是"可选项"：不转就有一半
   环境永远看不到。
2. **周围空旷、几乎没有回波时**，有效光束会少于 `min_beams`，此时判为
   `unknown`（证据不足）而不是 `lost`（定位丢失）——宁可不下结论，也不误报。
   面板上的「命中 / 有效」能直接看出有多少激光点参与了判断。

> 被裁掉的角度填的是 `inf`，会被体检作为"无回波"自动跳过，
> 因此裁剪不会污染命中率 —— 它只影响能看到的范围。

### 判定与迟滞

| 判定 | 条件 |
|---|---|
| `wrong` | 硬判据命中 —— **立即生效**，不需要确认 |
| `good` | 中位距离 ≤ `good_median_m`（默认 0.20 m）且图外端点比例正常 |
| `weak` | `good_median_m` < 中位距离 ≤ `weak_median_m`，或图外端点比例 > `max_off_map_ratio` |
| `lost` | 中位距离 > `weak_median_m`（默认 0.45 m） |
| `unknown` | 数据不足或超过 `stale_seconds` 没有新数据 |

> **为什么用中位距离而不是命中率**：在本车 my_map 上实测，最优位姿的命中率
> （0.15m 容差）也只有 **0.46~0.52**，永远达不到 0.6 的阈值 —— 用它做判据会
> 导致"永远报不出良好"。而端点到最近障碍的**中位距离**区分得很干净：

| 位姿 | 中位距离 | 命中率@0.15m |
|---|---|---|
| 与地图吻合的位姿 | **0.12 ~ 0.17 m** | 0.46 ~ 0.52 |
| AMCL 一个明显错的位姿 | **0.47 ~ 0.59 m** | 0.13 ~ 0.19 |
| 随机乱放 | 0.40 ~ 3.97 m | 0.00 ~ 0.21 |

命中率仍会上报（`hit_ratio`），只作诊断参考，不参与判定。
距离变换每张地图只算一次（本车地图约 0.12 秒）并缓存。

> **位姿来源**：体检优先用 TF `map->base_footprint`。AMCL 在车静止时受
> `update_min_d/a` 门控**不会更新 `/amcl_pose`**（实测会陈旧到几分钟），
> 而 `map->odom` 变换是持续发布的 —— 只有 TF 拿得到当前值。

`good`/`weak`/`lost` 需要**连续 3 次**同样结论才对外发布，避免单帧抖动；
`wrong` 因为是确定性判据，立即生效。

### 接口

| 方法 | 路径 | 角色 | 说明 |
|---|---|---|---|
| GET | `/api/localization` | 管理员 | 定位体检结果（`/api/state` 里也有 `localization` 字段） |
| POST | `/api/localization/global-relocalize` | 管理员 | `{mode: "global"\|"nomotion", updates: N}` |
| GET | `/api/relocalization` | 管理员 | **全局重定位流程**状态（`/api/state` 里也有 `relocalization` 字段） |
| POST | `/api/relocalization/start` | 管理员 | 启动全局重定位流程（**会动车**；预检不过返回 409 + 原因） |
| POST | `/api/relocalization/abort` | 管理员 | 中止并立刻停车（任何状态下都可用） |

`mode=global` 调用 AMCL 的 `/amcl/reinitialize_global_localization`（粒子铺满地图），
随后按 `updates` 次、每 0.5 秒调用一次 `/amcl/request_nomotion_update`
（让 AMCL 在**静止**时也能用当前扫描更新）。AMCL 未运行时接口返回 409 并给出明确原因。

### 相关参数

| 参数 | 默认 | 说明 |
|---|---|---|
| `localization_check` | `true` | 是否启用体检 |
| `localization_check_scan_topic` | `/scan_filtered` | 体检用的激光（与 AMCL 同一份数据），没有则自动退回 `/scan` |
| `localization_check_beam_step` | `4` | 每几条光束取一条（2000 线雷达降采样，控制 CPU） |
| `localization_check_good_median_m` | `0.20` | 中位距离 ≤ 此值判为良好 |
| `localization_check_weak_median_m` | `0.45` | 中位距离 > 此值判为丢失 |
| `localization_check_hit_tolerance_m` | `0.15` | 仅用于诊断用的命中率 |
| `localization_check_min_beams` | `40` | 参与打分的有效光束下限 |
| `localization_check_max_range` | `0.0` | 0 表示用 LaserScan 自带的量程 |
| `relocalize_service` | `/amcl/reinitialize_global_localization` | 全局重定位服务 |
| `nomotion_update_service` | `/amcl/request_nomotion_update` | 免运动更新服务 |

体检在 ROS 线程上以约 2 Hz 运行（每 5 个 tick 一次），结果随 `/api/state` 一起下发。

### 线程模型

- HTTP 线程只修改调度器状态（计数、请求、确认、模式），全部在锁内完成，
  绝不直接调用 `PatrolRuntime`。
- ROS 线程在 `PatrolNode._tick()` 中调用 `StationScheduler.tick(runtime, submit)`，
  由它负责派发、状态对账、到站放行与撤回；因此不存在跨线程操作导航状态的竞争。

## 全局重定位流程（整圈 → 搜索 → 判定 → 交接 → 复核）

> 本文档描述的是**搜索后端**（CBGL）之上的**集成层**：把「原地转一圈 → 必要时直行探索
> → 激光匹配地图出位姿」这条流程做成一条可测、可控、失败必停车的状态机。
> 搜索后端本身在 `cbgl_ros2` 包里（服务 `/global_localization`）。

### 为什么需要它

车被搬动、或开机时初始位姿设错之后，**AMCL 不会怀疑自己**：本项目的
`recovery_alpha_slow/fast = 0.0` 已经把 AMCL 内置的随机粒子注入彻底关掉，它连
"我可能丢了、撒粒子找找"这个机制都没有。所以恢复必须由外部显式发起：

| 环节 | 用什么 | 为什么不用 AMCL 自己 |
|---|---|---|
| **检测** | 定位体检（`localization_check.py`） | 不依赖 AMCL 的内部信心 |
| **恢复** | 本流程（整圈 + CBGL 搜索 + 体检复核） | 需要"完全不假设初始位姿"的全局搜索 |

搜索后端选型与实测（真实地图 `my_map_20260922` + 真实扫描）：CBGL 的 sift（CAER 排序）
阶段在细网格 `dl30/da64` 下给出 **0.059 m** 位置误差、**约 3.05 s**，真值盆地与次佳盆地
的 CAER 相差 **5.0 倍**；带 FSM 精配准的变体在本车（约 131° 盲区）会把 CAER 从 ~318
"精化"到 ~1185，**必须关闭**（`do_fsm: false`，已是节点默认值）。

### 为什么是"转一圈"

本车雷达（`lslidar X10` + `angle_disable_min/max: [9000]/[27000]`）实测可用视场只有
约 **180°**，而驱动仍然把 `angle_min/angle_max` 写成 `±π`。**单帧只能看到一半环境**，
后方是盲区（被裁掉的角度填 `inf`）。所以：

1. 原地转满一圈，过程中按**实测角度**把每一帧的端点转到同一参考姿态下累积；
2. 合成一帧**整圈 360°** 扫描（机器人坐标系）交给搜索后端；同时**保留最新那一帧**
   作为第二个输入（见下节「搜索用哪个输入」）；
3. 转完停稳后再合成，因此合成结果与车**当前**朝向一致，返回的位姿可以直接当
   `base_footprint` 在 `map` 下的位姿用。

> **雷达不在旋转中心（合并的几何前提）**：车是绕 `base_footprint` 转的，而雷达装在离它
> **(x = 0.278 m, y = 0.200 m)**、半径约 0.34 m 的位置（2026-10-20 实测）。当帧朝向为 ψ
> 时雷达原点在车体系里是 `R(ψ)·L`，所以激光系的点 p 必须**先平移再加旋转**：
> `p_base = R(ψ)·(L + p)`。漏掉这一步（"只转不挪"）会让每个点偏掉最多 |L| ≈ 0.34 m，
> 整圈合成结果被抹成一环拖影 —— 同一台雷达、同一处场景、同一个后端：单帧 CAER **138.8**，
> 拖影合并帧 **1099.3**（越低越好，也就是差 8 倍）。偏移由
> `relocalization_laser_offset_x/_y` 给出；传感器装在旋转中心时把两者设成 `0` 即回到旧行为。

### 状态机

实现：`wheeltec_patrol/relocalization.py`（**不 import rclpy**，可脱离 ROS 单测）。
由 `PatrolNode._tick()`（ROS 线程，10 Hz）推进；HTTP 线程只读状态、投命令。

| 顺序 | 状态 | 做什么 | 失败/超时怎么办 |
|---|---|---|---|
| 1 | `precheck` | 预检：任务空闲、栈在线、有地图、激光新鲜、搜索后端就绪 | **直接拒绝并给出原因**（HTTP 409），**绝不动车** |
| 2 | `rotate` | 原地整圈，闭环实测角度；累积扫描；停稳后合成整圈扫描 | 旋转超时 / 激光中断 / 拿不到实测位姿 / 朝向连续跳变 → 停车并失败 |
| 3 | `search` | 反复发布输入给后端，再调 `/global_localization`（阻塞 1~4 s）；**一轮问两次**：最新单帧 → 整圈合并 | 搜索失败 / 超时 → 停车并失败 |
| 4 | `decide` | 两个答案走**同一套**闸门（CAER 断层、候选簇离散度、位姿是否在自由空间），取更可信的那个 | 两个都不通过 → 探索；探索用尽 → 干净失败（报"错得少"的那个并列出两个分数） |
| 5 | `explore` | 直行一段（闭环实测距离，默认 1.5 m @ 0.15 m/s）后**重新整圈**再搜 | 被挡住（前进不足）→ 停车并失败 |
| 6 | `handoff` | 以小协方差把位姿发到 `/initialpose`（AMCL 接管跟踪） | 发布异常 → 停车并失败 |
| 7 | `verify` | 看定位体检是否在 `verify_timeout` 内给出 `good`（且至少有 3 次**新的**更新） | 没到 `good` → 停车并失败，并报出最后判定 |
| 8 | `done` / `failed` | 结构化结果（位姿、CAER、分离度、搜索/探索次数、耗时、失败原因） | 无论成败都**停车**、清状态 |

> **`verify` 失败 ≠ 位姿没发出去**：交接（`handoff`）在复核之前，所以复核不过时
> `/initialpose` 其实已经发了，AMCL 可能已经按它收敛。流程只是**不把这次当成成功**
> （结果里写明 `final_state: failed` 与原因），此时请以管理端「定位体检」面板为准，
> 必要时再点一次「全局重定位」或用手动初始位姿纠正。

### 判定规则：CAER 断层（核心）

搜索后端返回的 `caer` **越低越好**。本车实测：

| 场景 | CAER | 结论 |
|---|---|---|
| 细网格真值盆地（前 4 名） | 269 / 365 / 460 / 536 | 答案正确 |
| 细网格次佳盆地 | 1346 | 断层 **5.0 倍** |
| 默认（粗）网格，答案正确 | 311.7 | 可用 |
| 默认（粗）网格，答案错误 | ~700 | 必须拒绝 |
| 同一天同一节点第二次调用（答案同样正确） | 299.9 vs 次佳 392.2 | 断层只有 **1.31 倍** → **拒绝** |

所以 `decide` 用**闸门**而不是"看起来还行"：

1. **位姿必须落在自由空间**（与体检同一套硬判据：出地图或周围有障碍 → 直接否）；
2. **断层**：`次佳簇 best_caer / 最佳簇 best_caer ≥ relocalization_margin_min_ratio`
   （默认 **2.0**）。只有一个候选簇时视为"无竞争盆地"，不计算断层；
3. **候选簇离散度**：最佳簇成员两两最大距离 ≤ 1.0 m、最大朝向差 ≤ 60°
   （CBGL 的聚类半径是 0.5 m / 30°，取 2 倍是因为"链式"聚类允许成员两两超出半径）；
4. **绝对闸门**：`caer ≤ relocalization_max_caer`（默认 **450**，`0` 表示关闭）。
   这一条是**候选话题缺席时唯一的证据**（只有 Trigger 字符串时拿不到簇分数），
   所以默认开着；换地图/换网格后**必须重新标定**。

> **不通过就不交接**：断层薄的时候流程会去直行探索、重新整圈再搜（默认最多 2 次），
> 用尽后干净失败。宁可失败，也不把一个可能落在错误盆地的位姿交给 AMCL ——
> 后者是"自信地错"，比"没有定位"危险得多。

### 搜索用哪个输入：单帧还是整圈合并

一轮 `search` 默认问后端**两次**，用同一套闸门评，取更可信的那个
（`relocalization_search_single_frame`，默认 `true`）：

| 输入 | 是什么 | 谁先问 |
|---|---|---|
| `single` | 整圈过程中**最后一次收到的那一帧**原样扫描（一次真实测量，不合并） | 先 |
| `merged` | 整圈合并出来的 360° 扫描（`/relocalization/scan`，原来的唯一输入） | 后 |

**为什么不再只信合并帧**（2026-10-20 车上实测，同一处场景、同一个后端、同一个网格）：

| 输入 | 覆盖 | CAER | 结论 |
|---|---|---|---|
| 整圈合并扫描 | 351°，976/1000 束有回波 | **943.3** | 被绝对闸门拒掉（上限 450） |
| 其中单独一帧 | 285 束有效 | **138.8** | 闸门放行，交给 AMCL 后体检 `good`（中位 0.00 m、命中率 99%） |

一句话：**在车上实测，单帧可以比整圈合并扫得更好** —— 把很多帧拼成整圈会把每帧的
噪声摊到整圈上、局部细节被抹平，CAER 反而涨上去。所以两个输入都问，谁更可信用谁。

选择规则（`choose_search_attempt`，纯函数）：

1. **通过闸门的优先**于没通过的（位姿可不可信比分数漂亮更重要）；
2. 两个都通过时看**分离度**（次佳簇 / 最佳簇的 CAER 比值，就是判定规则里那个
   断层倍数）——大者胜；给不出分离度的（只有一个候选簇，或候选话题缺席只剩
   Trigger 字符串）排在能给出分离度的**后面**；
3. 分离度并列时用**CAER 低的**兜底；完全并列时先问的（单帧）胜出；
4. 两个都没通过时反过来按"错得少"排（CAER 低的优先），用它的失败原因，并把
   **两个分数**都写进消息里，例如
   `唯一性不足且探索次数已用尽（2 次）：候选簇分离度不足：…；两个输入：单帧 CAER
   943.3；整圈合并 CAER 299.9（分离度 1.31）（取较好者：整圈合并）`。

胜出的输入会记录在结构化结果与状态里：`search_mode` = `single` / `merged`
（没有通过闸门的答案时，它表示"较好的那个"），界面上的消息也会点名，例如
`接受位姿 (11.574, 6.988, -28.6°)：CAER 138.8，分离度 3.73 倍（胜出输入：单帧，CAER 138.8）`。

代价与边界：

- **时间大致翻倍**：每次后端调用约 3~4 s（另加 0.5 s 发布等待窗），所以一轮从约 4 s
  变成约 9 s；`relocalization_search_timeout` 是**每次调用**各一份，整条流程的
  `relocalization_total_budget`（240 s）不变，仍然兜底。
- **单帧先问**：它是一帧真实测量，不经过合并几何（合并出问题时它不受影响），发布也
  最便宜、最可能在闸门里通过；两次调用各有独立超时窗口，所以顺序不会"饿死"第二次。
- 后端对某个输入**根本没给答案**（`ok=false`，如 `no usable scan: not centred`）时，
  仍会去问下一个输入；两个都没答案才按旧行为直接失败（不去白探索）。
- 把 `relocalization_search_single_frame` 设成 `false` 就是旧行为：一轮只问整圈合并，
  一次后端调用。

### 安全前提（预检，任一不满足就拒绝）

| 检查 | 不满足时的行为 |
|---|---|
| 没有巡逻任务在跑（`runtime.status ∈ TERMINAL_STATES`） | 拒绝：「有巡逻任务在进行中（…）」 |
| 没有进行中的工位叫车作业 | 拒绝 |
| 导航栈在线（`navigate_to_pose` 可用） | 拒绝 |
| 定位体检已启用（否则无法复核结果） | 拒绝 |
| 已收到 `/map` 且活动地图文件存在 | 拒绝 |
| 激光新鲜（默认 ≤ 2.0 秒前的帧） | 拒绝：「激光数据陈旧」 |
| 搜索服务 `/global_localization` 已就绪 | 拒绝：「搜索后端未就绪」 |
| 合并扫描话题**有订阅者**（否则后端一帧都收不到，等于白转） | 拒绝，并提示用 `scan_topic:=…` 启动后端 |
| 拿得到实测位姿（TF 或 `/odom_combined`） | 拒绝 |

另外三条硬约束：

- **绝不自动触发**：只有 `POST /api/relocalization/start`（或界面按钮）会动车；
  体检结论变坏**不会**自己发起重定位（有单元测试守着）。
- **运动期间拒绝冲突操作**：全局重定位进行中时，`/api/mission/start`、
  `/api/localization/initial-pose`、工位叫车、`/api/stack/start` 一律拒绝（409）；
  `stack_stop`（紧急出口）仍可用，但会**先中止重定位并停车**。
- **中止随时可用**：`POST /api/relocalization/abort` 会停车并回到 `idle`；
  节点退出（`destroy_node`）时也会先停车。

### 与机器人的接线（现场核对过的事实）

| 项目 | 默认 | 说明 |
|---|---|---|
| 运动通道 | `Twist` → `/cmd_vel_smoothed` | 底盘订阅的是 `/cmd_vel`，而该话题由 **collision_monitor** 发布（`cmd_vel_in_topic: cmd_vel_smoothed`、`cmd_vel_out_topic: cmd_vel`）。发到平滑器输出 = 保留 Nav2 的**碰撞急停保护**。若车上没有 collision_monitor，请改成 `/cmd_vel` |
| 旋转闭环 | `odom_combined → base_footprint` | 实测命令 364.7°/s 只转出 164.6°/s（速度平滑器/底盘限幅），**按"命令角速度 × 时间"记账必然转不够**，所以按实测角度积分。默认取里程计而不是 `map → base_footprint`：AMCL 在重定位过程中粒子会整体跳变，map 系的差分会把跳变当成车体旋转（可用 `relocalization_pose_source:=map` 改回论文口径） |
| 合并扫描 | 发布到 `/relocalization/scan`，`frame_id = base_footprint` | **必须**让搜索后端订阅同一个话题：`ros2 run cbgl_ros2 cbgl_node --ros-args -p scan_topic:=/relocalization/scan`。声明成 `angle_min=-π / angle_max=+π` 的整圈是刻意的：CBGL 的 `check_scan()` 只按声明范围判"是否以传感器朝向为中心"。**单帧输入发的是同一个话题**（`frame_id` 相同、内容就是那一帧的原样 ranges），后端侧不需要任何改动 |
| 候选话题 | `/cbgl_node/candidates` | 节点的 `candidates_topic` 默认是 `~/candidates`，而 ROS 2 里 `~` 展开成**节点全名**（`/cbgl_node`），所以不是 `/candidates`。搜索**失败时该话题不发任何消息**，因此保留了"解析 Trigger 字符串"的退路（此时只能靠绝对闸门判唯一性） |
| 交接 | `/initialpose`，协方差 `0.05 / 0.05 / 0.06854` | 比 RViz 手点初值（0.25）小一个量级：这是搜索后端 6 cm 级的答案。**不**自己发布 `map → odom`，那是 AMCL 的职责 |

### 接口

```http
POST /api/relocalization/start
Authorization: Bearer <token>
Content-Type: application/json

{"overrides": {"explore_distance": 1.0, "margin_min_ratio": 2.5}}

→ 200 {"ok": true, "relocalization": {"state": "rotate", "active": true, ...}}
→ 409 {"ok": false, "error": "有巡逻任务在进行中（running），请先取消或等它结束"}
```

可用的 `overrides`（其余参数只能改 ROS 参数后重启）：`rotation_rate`、
`rotation_target_deg`、`rotation_timeout`、`explore_distance`、`explore_speed`、
`max_explore_attempts`、`margin_min_ratio`、`max_caer`、`verify_timeout`、`total_budget`。

`GET /api/relocalization`（`/api/state` 里也有 `relocalization` 字段）返回当前状态、
已转角度、搜索/探索次数、分离度、最后一次的完整结果与失败原因。

计数口径（两个数含义不同，别混着用）：

| 字段 | 含义 |
|---|---|
| `searches`（= `search_visits`） | **搜索轮次**：转完一圈之后的那个搜索，与 `explores` 对称（轮次 = 1 + 探索次数）。界面上的"搜索 / 探索"用的就是它，含义没变 |
| `search_calls` | **后端调用次数**：单帧输入打开时每轮 2 次（单帧 + 整圈合并），关掉时每轮 1 次 |
| `search_mode` | 这一轮**胜出的输入**：`single` / `merged`（没有通过闸门的答案时 = "较好的那个"） |
| `searches_detail` | 逐次后端调用的记录：`index`（第几次调用）、`visit`（第几轮）、`input`、`ok`、`caer`、`margin`、`accepted`、`selected`、`x/y/yaw_deg`、`source`、`message` |

### 参数与默认值

| 参数 | 默认 | 说明 |
|---|---|---|
| `relocalization_enabled` | `true` | 是否启用整条流程（关掉则接口返回 503） |
| `relocalization_service` | `/global_localization` | CBGL 的 `std_srvs/Trigger` 服务 |
| `relocalization_candidates_topic` | `/cbgl_node/candidates` | 候选 JSON 话题（`std_msgs/String`） |
| `relocalization_scan_topic` | `/relocalization/scan` | 合并扫描发布到哪（须与后端 `scan_topic` 一致） |
| `relocalization_scan_frame` | `base_footprint` | 合并扫描的坐标系 |
| `relocalization_require_scan_subscriber` | `true` | 该话题没有订阅者时拒绝启动（否则整圈白转） |
| `relocalization_pose_source` | `odom` | 闭环位姿来源：`odom`（推荐）或 `map` |
| `relocalization_rotation_backend` | `cmd_vel` | 目前只支持 `cmd_vel`（Nav2 spin 动作在本车参数里是注释状态，未标定） |
| `relocalization_cmd_vel_topic` | `/cmd_vel_smoothed` | 运动话题（经 collision_monitor 获得碰撞保护） |
| `relocalization_rotation_rate` | `0.6` | 整圈角速度 rad/s（约 34°/s，慢速优先） |
| `relocalization_rotation_target_deg` | `360.0` | 目标转过角度 |
| `relocalization_rotation_timeout` | `60.0` | 旋转超时（秒） |
| `relocalization_rotation_settle` | `0.5` | 停转后再等多久才合成扫描（等车真停稳） |
| `relocalization_pose_timeout` | `3.0` | 拿不到实测位姿多久就放弃 |
| `relocalization_scan_timeout` | `3.0` | 旋转期间多久没有**新的一帧**激光就放弃 |
| `relocalization_max_yaw_jumps` | `3` | 实测朝向跳变（位姿源不可信）允许的重来次数 |
| `relocalization_search_timeout` | `25.0` | 搜索超时（实测 3.05 s，留足余量）；**每次后端调用**各一份 |
| `relocalization_search_publish_settle` | `0.5` | 先反复发布本轮输入、再调服务的时间窗（每个输入各一次） |
| `relocalization_search_single_frame` | `true` | 一轮 `search` 里除整圈合并外，再用**最新单帧**问一次，取更可信者（见「搜索用哪个输入」）；`false` = 旧行为（只问整圈合并） |
| `relocalization_candidates_grace` | `0.3` | 服务先回、候选话题稍晚到时多等的时间 |
| `relocalization_explore_distance` | `1.5` | 探索直行距离 m（闭环实测） |
| `relocalization_explore_speed` | `0.15` | 探索速度 m/s |
| `relocalization_explore_timeout` | `25.0` | 探索超时（秒） |
| `relocalization_explore_min_progress` | `0.3` | 前进不足此值视为被挡住 → 直接失败 |
| `relocalization_max_explore_attempts` | `2` | 探索次数上限（搜索次数 = 1 + 该值） |
| `relocalization_margin_min_ratio` | `2.0` | **CAER 断层下限**（次佳簇 / 最佳簇） |
| `relocalization_max_caer` | `450.0` | CAER 绝对上限（越低越好）；`0` = 关闭 |
| `relocalization_min_cluster_size` | `1` | 最佳候选簇成员数下限 |
| `relocalization_max_cluster_spread_m` | `1.0` | 最佳簇位置离散度上限 |
| `relocalization_max_cluster_spread_deg` | `60.0` | 最佳簇朝向离散度上限 |
| `relocalization_pose_clearance` | `0.10` | 位姿离障碍物多近算"车在墙里" |
| `relocalization_verify_timeout` | `12.0` | 体检复核窗口（秒） |
| `relocalization_verify_min_updates` | `3` | 交接后至少要看到几次**新的**体检更新（迟滞需 3 次） |
| `relocalization_handoff_settle` | `1.0` | 发完 `/initialpose` 再开始计时复核 |
| `relocalization_total_budget` | `240.0` | 整条流程的总预算（秒），任何状态超了都停车 |
| `relocalization_merge_beams` | `0` | 合并扫描光束数；`0` = 用源扫描的光束数 |
| `relocalization_min_merged_bins` | `32` | 合并后有回波的栅格下限（后端自己要求 ≥16） |
| `relocalization_max_range` | `0.0` | 合并时的量程上限；`0` = 用 LaserScan 自带量程 |
| `relocalization_laser_offset_x` | `0.278` | 雷达相对旋转中心（`base_footprint`）的固定偏移 x，m，车体系（2026-10-20 实测） |
| `relocalization_laser_offset_y` | `0.200` | 同上 y；两者一起构成偏移 L，`0`/`0` = 传感器装在旋转中心（旧行为） |
| `relocalization_scan_max_age` | `2.0` | 预检要求激光不旧于此秒数 |
| `relocalization_handoff_cov_xy` | `0.05` | 交接协方差（x/y） |
| `relocalization_handoff_cov_yaw` | `0.06854` | 交接协方差（yaw） |

### 测试

整条流程都有单元测试，**不需要 ROS、不需要真车**：

~~~bash
python3 -m pytest test/test_relocalization.py -q      # 72 条：整圈/探索/两输入择优/各失败路径/停车/合并几何
~~~

测试用假机器人（假位姿、假激光、假搜索后端、假体检）驱动**真实状态机**，
其中假底盘刻意把命令角速度砍到 45%（复现实测的 364.7°/s → 164.6°/s），
用来证明整圈是闭环的；失败路径逐条断言"一定停车"。

假搜索后端是**scan-aware** 的：它按"这次收到的是单帧还是整圈合并"给出不同的答案，
所以"单帧通过、合并帧被拒"这类现场情形（CAER 138.8 vs 943.3）可以原样复现；
测试也会断言喂进去的**确实**是一帧真实测量与**确实**是整圈合并（类型、盲区束数、
覆盖度、参与合并的帧数），以及一轮到底调了几次后端。

合并几何另有**合成真值**测试（不需要真车）：矩形房间里按真实几何（雷达在
`(0.278, 0.200)`、每 5° 一帧、180° 视场、1000 束）逐束射线求交生成整圈扫描，
合并后每个点到墙面的距离都 < 3 cm（实测 max 15.3 mm、mean 5.2 mm）；同一个场景
按"雷达在旋转中心"合并（偏移 `0`）则整环向内缩 |L| = 0.342 m（实测 mean 0.3428 m），
这条就是本 bug 的回归。
