# AGENTS.md（工作区入口）

本工作区是 Wheeltec 巡逻小车的 ROS 2 工作区。**项目管理文档只看 `pm/`。**

## 新会话先做这几件事

1. 读 [pm/AI.md](pm/AI.md) —— AI 操作手册（读什么、怎么更新、硬约束）。
2. 读 [pm/00-状态.md](pm/00-状态.md) —— 一屏状态卡。
3. 需要机器字段：`python pm/tools/pm.py status`。
4. 要动代码或改文档：先 `python pm/tools/pm.py refresh`（取车上快照 + 重生成代码地图 + 校验）。

## 代码基准在小车

最新代码在树莓派 `/home/gdut/ros2_ws`（`ssh gdut@192.168.1.101`，免密可用）。Windows 下的 `ros2_ws` 只是镜像，**可能滞后**。

- 动代码前：`python pm/tools/pm.py car` 看差异（会打印仅车上/仅本机/有差异的文件）。
- 需要同步到本地：`python pm/tools/pm.py pull wheeltec_patrol`（默认演练，`--yes` 才写，写前自动备份）。
- 不要把"本地能跑"当作结论，构建与测试以车上 `colcon` 为准。

## 项目管理要跟着更新（每次改动都要做）

- 完成一件事：改 `pm/50-任务清单.md` 状态 + `pm/00-状态.md` 能力/下一步 + 新建 `pm/80-日志/<日期>-<标题>.md`。
- 改接口/定位/建图：同步 `pm/30-数据与接口.md`、`pm/25-定位与建图.md`。
- 改动之后跑一次 `pm.py check`，0 错误才算收尾；快照超过 72 小时 `check` 会提醒。

## 硬约束（其余见 pm/AI.md）

- 说明、进度、决策只写 `pm/`；`src/` 只放代码。
- 文档以代码为准；冲突时改文档。
- 不写 token、密码、隐私；密钥只在树莓派 `/home/gdut/.config/wheeltec_patrol.env`。
- git 只做到 `commit`，`push` 由本人执行。
- 改安全边界（急停、速度、`robot_radius_m`、鉴权）或要动真车前，先问人。
