# G1 导航 / 展览与巡逻优化 — 验证报告（2026-11-27）

目标机：`unitree@192.168.252.40`（Ubuntu 20.04 / ROS Noetic / Jetson，有线 eth0 192.168.123.164）
参考项目：`https://github.com/hu43/Unitree_GO2`（go2-ai 分支，Go2 / ROS2 / SCAN-Planner 的展厅导览控制台）

---

## 一、架构决策（按用户确认）

| 项 | 决策 |
|---|---|
| 导航/导览运控归属 | **先统一归 G1 平台**：建图与导航均由 Tang 的 `LocoClient`/MPC 驱动底盘；导航时由 `move_base + TEB` 承担 scan 的"规划 + 避障"角色；导览执行器复刻 scan 的停止/重录/跳过语义。验证通过后再评估是否移植 SCAN-Planner。 |
| 路径中断逻辑 | 采用 scan `Tour.stop()` 的语义：**取消目标 + 零速 + StopMove + 保留导航栈存活 + 允许摇杆接管**，不再靠杀进程。 |
| 巡逻 | 执行次数/圈间隔可配置，前端默认 1 次（单次执行）；0 = 无限循环，直到手动停止或摇杆接管。 |
| 验证 | 已获批清场 + 监护下低速真机测试。 |

## 二、修复的关键缺陷

1. **避障实际失效（最重要）**
   - 局部 costmap 的 `plugins` 只有 `inflation_layer`，障碍层从未加载。
   - costmap 订阅的 `/vlp_points`、`/scan` 都没有发布者，`top_laser_link` 也无 TF。
   - 结论：修复前 TEB "看不到"任何障碍物。

2. **前端导览事件全部失效**
   - `socket.on('exhibition_status' / 'exhibition_progress' / 'nav_health')` 注册在 `initSocket()` 之外且在 `socket` 赋值之前执行 → 监听器绑定到 undefined，界面不刷新。

3. **Web 服务随机崩溃（SEGV/ILL）**
   - `odom_sub` 是局部变量，DDS 回调线程仍在用它时对象可能被 GC → SEGV；BMS 订阅此前已因同样原因加过全局引用，odom 漏了。
   - `ChannelFactoryInitialize` 在 SocketIO 的 `virtual_remote_init` 与主 SDK 初始化线程中可能并发调用 → 偶发崩溃。已加互斥锁并复用订阅对象。

4. **导航/建图停止后残留孤儿节点**
   - 原 `stop_navigation`/`stop_mapping` 只杀 roslaunch，localizer/livox/map_server/octomap 会残留占用 CPU。

5. **运行期改写 launch 源文件**
   - 原 `start_navigation` 直接重写 `gridmap_load.launch`/`navigation.launch`，切图会留下持久修改。现改为 launch 参数传入。

6. **MPC 的 plan 门控**
   - 原 MPC 订阅 `/move_base/GlobalPlanner/plan`，plan 为空即清零目标速度，会阻断到位后的原地转向与手动控制。已删除，改为 `/cmd_vel` 超时看门狗（0.5s 减速 → 0.3s 后 StopMove → 静默）。

## 三、改动清单

远程路径（`HIGH=/home/unitree/tang/WK/unitree_sdk2_python/example/g1/high_level`，`NAV=/home/unitree/tang/WK/G1Nav2D`）：

| 文件 | 变更 |
|---|---|
| `$HIGH/web_arm_control/app.py` | 导览执行器接入；暂停/继续/跳过/进度；重录定点；地图元数据与不匹配保护；摇杆接管；急停；导航生命周期清理；建图清理；`selected_map` 持久化；DDS 崩溃修复 |
| `$HIGH/web_arm_control/templates/index.html` | 路径点"重录"、编辑器"用当前位置重录"、执行次数/圈间隔/限速/模拟执行、进度条、暂停/继续/跳过/停止、路径列表地图标记、事件注册修复、删除旧巡逻死代码 |
| `$HIGH/exhibition_tour_runner.py` | **新增**：常驻导览状态机（命令/状态 JSON 文件交互），支持 start/pause/resume/skip/stop、循环次数/间隔、定位丢失暂停、受阻恢复、舞蹈安全退出、`--dry-run` |
| `$HIGH/g1_control_mpc_stable_fast.py` | 去除 plan 门控；`/cmd_vel` 超时看门狗与静默；限速 0.9/0.4/1.2；`/mpc_enable` 启停；异常保护 |
| `$NAV/src/movebase/param/costmap_params.yaml` | 局部 costmap 加载 obstacle_layer；观测源统一为 `/scan`(base_link)；全局 inflation 20→0.55、局部 0.35；局部窗口 3→4m |
| `$NAV/src/movebase/param/teb_local_planner_params.yaml` | 限速 0.9/0/0.8；polygon footprint 与 costmap 一致；`min_obstacle_dist 0.22`；goal tol 0.2/0.2；lookahead 3m；关闭 homotopy 多类降 CPU |
| `$NAV/src/movebase/param/move_base_params.yaml` | planner_frequency 2.0；新增 rotate_recovery |
| `$NAV/src/fastlio2/launch/navigation.launch` | 新增 `map_yaml/pcd_path/ground_pcd/camera_pipeline` 参数；接入 livox_scan；相机管线改可选 |
| `$NAV/src/movebase/launch/move_base.launch` | 移除未使用的 costmap_converter 加载 |
| `$NAV/src/movebase/launch/livox_scan.launch` | **新增**：`/base_link_cloud` → `/scan`（360°，0.25–6m，高度 -0.65~0.6m） |

备份：`/home/unitree/backup/nav_tour_20261127/`（app.py、index.html、MPC、costmap/TEB/move_base、navigation.launch、move_base.launch）
回滚脚本：同目录 `rollback_nav_tour.sh`（本地副本在 `g1_nav_tour_20261127/rollback_nav_tour.sh`）

## 四、验证结果（实测）

### 4.1 避障链路（静态）

| 检查 | 结果 |
|---|---|
| `/scan` 发布者 | `/livox_to_scan`，唯一且正常 |
| `/scan` 频率 | **9.95 Hz**（window 5） |
| `/scan` frame | `base_link`，721 波束，有效点 319 |
| `/scan` 量程分布 | min 0.99 m / 中位 1.67 m / max 5.92 m；正面（±0.45rad）min 1.67 m → **无地面误检** |
| 局部 costmap 插件 | `obstacle_layer` + `inflation_layer` ✅ |
| 局部 costmap 数据 | 80×80，age **0.01 s**，unknown **0%**，lethal **1.28%**，inflated **4.7%** → 障碍层真实生效 |
| 全局 costmap 数据 | 864×610，lethal 15.73%（静态地图）+ inflated 15.0% |
| `/cmd_vel` 发布者 | 仅 `/move_base`（MPC 与 smoother 为订阅者） |
| TEB 生效参数 | max_vel_x 0.9、yaw_goal_tolerance 0.2、recovery=[conservative_reset, rotate_recovery] |

### 4.2 导航 / 建图生命周期

| 检查 | 结果 |
|---|---|
| 启动导航 | 成功；VNC 5902、noVNC 6080（`/vnc.html` HTTP 200）、`/` 200 |
| 停止导航 | 端口全释放，无残留 ROS 节点（修复前会残留 localizer/livox/map_server） |
| 启动/停止建图 | 正常；停止后 map_builder/octomap/livox 全部清理（修复前残留） |
| 地图记忆 | 服务重启后自动恢复 `test0` |
| Web 服务稳定性 | 多轮重启 + 2 个浏览器客户端并发，`NRestarts=0`（修复前每 3–5 秒 SEGV/ILL 循环） |

### 4.3 导览状态机（dry-run，不移动）

| 项 | 结果 |
|---|---|
| 启动（6 站） | `traveling → acting → ... → done` |
| 暂停 / 继续 | `paused` → `acting` 正常恢复 |
| 跳过讲解 | 直接进入下一站 |
| 停止 | `stopped`，`exhibition_running` 自动复位（修复前该标志会卡死） |
| 无限循环（repeat=0） | 正常进入下一圈；停止后退出 |
| 地图不匹配保护 | 路径记录 `zhanting`、当前 `test0` → HTTP 409 拒绝；传 `force=true` 才执行 |
| 重录定点 | 用当前 TF 覆盖点位并落盘（`(0.004, -0.023, 3.025)`） |
| 进度事件 | `exhibition_progress` 正常推送（状态、第 i/N 站、距离、圈数） |

### 4.4 真机低速测试（清场 + 监护）

| 场景 | 结果 |
|---|---|
| 单点导航 0.34 m @0.3 m/s | 正常出发 → 到达判定（dist 0.17）→ 讲解阶段 → 完成 |
| 运行中停止 | 接口 **884 ms**；速度→0；导航栈保持运行（修复前 7.1 s） |
| 摇杆接管 | 接口 **8 ms**；导览停止、恢复走路 FSM 501；随后手动指令使机器人移动 **0.75 m** |
| 急停（行进 0.22 m/s） | 接口 **783 ms**；1 s 内速度降至 ~0.03 m/s，3 s 内为 0；导览停止、导航栈存活 |
| 避障（物理障碍） | 未做人工摆放障碍测试；但局部 costmap 已由 `/scan` 产生真实 lethal 栅格（1.28%），链路已通 |

## 五、已知限制与注意事项

1. **电量**：测试结束时机身电量约 14%，继续运动测试前请充电。
2. **障碍物物理测试**：建议在监护下用软质障碍物在侧前方 1 m 处验证 TEB 绕行/停障；当前 `/scan` 高度带设为 -0.65~0.6 m（相对 base_link），若现场地面反光或漏检低矮物，调整 `livox_scan.launch` 的 `min_height/max_height`。
3. **一键展览（legacy）**：`/api/start_exhibition` 仍调用 `multi_nav_hys.py`（硬编码远距离站点），本次未做真机运行测试，仅将其停止路径改为优雅停止。
4. **限速**：TEB YAML 上限 0.9 m/s；前端"限速"输入（默认 0.5）通过 dynamic_reconfigure 在导览启动时下发，若 TEB 参数服务不可用会自动回退 YAML 值。
5. **MPC 常驻**：`/api/toggle_loco` 启动的 MPC 在无 `/cmd_vel` 时保持静默，不与手动控制抢底盘；建图时请保持 MPC 未运行或静默（当前建图入口会自动禁用 MPC）。
6. **SCAN-Planner 移植**：按决策留待后续评估阶段。

## 六、回滚

```bash
sudo bash /home/unitree/backup/nav_tour_20261127/rollback_nav_tour.sh
```
脚本会先优雅停止导览/导航/运控，再恢复 8 个备份文件、删除 2 个新增文件与运行目录，最后重启 `web_arm_control` 并打印健康状态。

---

## 七、补充（2026-11-27 下午，现场问题修复）

### 7.1 现场现象
用户反映"机器人不走动"。实测：导览处于 traveling，move_base 有 212 点全局路径且状态 ACTIVE，`/cmd_vel` 有输出（前进约 -0.03 m/s、转向 -0.34 rad/s），但底盘速度始终为 0；随后反复出现 "8s 无位移" 恢复。

### 7.2 根因
`unitree_mpc_controller` 未注册到 ROS master：MPC 进程 13:31 启动，而导航（rosmaster）14:02 才启动。进程存活、界面显示 "MPC · 1 档"，但 `/cmd_vel` 的订阅者只有 velocity_smoother，MPC 不在 ROS 图中 → 速度无人转发。判据：
- `rosnode list` 无 `/unitree_mpc_controller`
- `rostopic info /cmd_vel` 订阅者缺 MPC
- 手动 `rostopic pub /cmd_vel 0.2` 无运动
- 直接 `LocoClient.Move` 可使机器人转动（硬件正常）

### 7.3 立即处理
在导航运行状态下重启 MPC → 节点注册成功，机器人恢复行走（实测 0.35 m/s，目标距离 3.28 → 0.28 m），并完整跑完 6 站导览（done）。

### 7.4 代码加固（已部署）
1. `_loco_start`：启动后校验 `rosnode list` 是否含 `/unitree_mpc_controller`，未注册则终止并返回"请先启动导航"；导航未运行时直接拒绝启动 MPC。
2. `_ensure_loco_running` / `start_navigation`：发现"僵尸 MPC"（进程在但未注册）自动重启。
3. `g1_control_mpc_stable_fast.py`：启动前用 `rosgraph` 等待 master（最长 60 s），注册失败退出码 2，避免残留僵尸进程。

### 7.5 展厅讲解 TTS
导览讲解使用 **G1 机身内置 TTS**：`unitree_sdk2py.g1.audio.AudioClient.TtsMaker(text, speaker_id=0)`，走 DDS `voice` 服务（`rt/api/voice/request`），音量由执行器设为 100。不是 Go2 参考项目的 edge-tts，也不是小智/小野云端语音。文本来自路径点"语音内容"（`say_texts`，多条顺序播放），每条按字数估算时长（0.195 s/字）等待，无精确播放完成回调。

### 7.6 遗留观察
- FastLIO 重定位后原地存在约 ±0.25 m 的 TF 抖动，会使 TEB 的目标距离反复变化并偶发"8s 无位移"。若频繁出现，建议重新执行重定位或在 RViz 中确认定位质量。
- 导航服务重启后必须重新"重定位"，否则位置为原点默认值。
