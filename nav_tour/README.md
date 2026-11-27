# nav_tour —— G1 导航 / 展览与巡逻优化

本目录是 G1 综合控制平台（5000 端口）中「导航 + 展览与巡逻路径」的优化实现，
参考 [hu43/Unitree_GO2 · go2-ai](https://github.com/hu43/Unitree_GO2/tree/go2-ai)
展厅导览控制台的交互与状态机语义，但**不移植 SCAN-Planner**（那是 Go2 的 ROS2 栈，
G1 上不存在，底盘只能由 `unitree_sdk2py LocoClient` 驱动）。

完整验证记录见 [docs/VERIFICATION_REPORT.md](docs/VERIFICATION_REPORT.md)。

## 一、设计决定

| 项 | 决定 |
|---|---|
| 运控归属 | 建图、导航、导览统一由 Tang 的 `LocoClient` / MPC 驱动底盘；导航阶段由 `move_base + TEB` 承担 scan 的“规划 + 避障”角色 |
| 路径中断 | 采用 scan `Tour.stop()` 语义：取消目标 + 零速 + `StopMove` + **保留导航栈存活** + 允许摇杆接管（不再杀进程） |
| 导览控制 | 暂停 / 继续 / 跳过讲解 / 停止；执行次数与圈间隔可配（默认 1 次，0 = 无限） |
| 定点 | 支持“记录当前位置”和“重录”（用当前 TF 覆盖旧点位） |

## 二、文件与部署位置

| 仓库文件 | 机器人部署路径 |
|---|---|
| `high_level/exhibition_tour_runner.py` | `~/tang/WK/unitree_sdk2_python/example/g1/high_level/` |
| `high_level/g1_control_mpc_stable_fast.py` | 同上 |
| `config/costmap_params.yaml` | `~/tang/WK/G1Nav2D/src/movebase/param/` |
| `config/teb_local_planner_params.yaml` | 同上 |
| `config/move_base_params.yaml` | 同上 |
| `launch/navigation.launch` | `~/tang/WK/G1Nav2D/src/fastlio2/launch/` |
| `launch/move_base.launch` | `~/tang/WK/G1Nav2D/src/movebase/launch/` |
| `launch/livox_scan.launch` | 同上 |

Web 控制台（`web_arm_control/app.py`、`web_arm_control/templates/index.html`）
也随本次优化更新，`deploy_nav_tour.sh` 会一并部署。

## 三、关键改动

### 1. 避障链路（原本失效）
- 原局部 costmap 只加载 `inflation_layer`，障碍层从未加载；`/vlp_points`、`/scan` 都没有发布者。
- 新增 `livox_scan.launch`：`/base_link_cloud` → `/scan`（`pointcloud_to_laserscan`，360°，0.25–6 m，
  高度带 -0.65~0.6 m 相对 base_link）。
- `costmap_params.yaml`：局部加载 `obstacle_layer`；观测源统一为 `/scan`；全局膨胀 20→0.55、
  局部 0.35；局部窗口 4 m。
- `teb_local_planner_params.yaml`：限速 0.9/0/0.8，polygon footprint 与 costmap 一致，
  `min_obstacle_dist 0.22`，goal tol 0.2，关闭 homotopy 多类以降低 Jetson CPU 占用。
- `navigation.launch` 改为参数化（`map_yaml / pcd_path / ground_pcd / camera_pipeline`），
  不再在运行期改写 launch 源文件。

### 2. 导览执行器 `exhibition_tour_runner.py`
常驻状态机，Flask 通过原子 JSON 文件下发命令、读取状态（不依赖 Flask 进程内的 ROS）：

- 状态：`waiting / traveling / turning / acting / paused / paused_localization / recovering / stopped / done / error`
- 命令：`start / pause / resume / skip / stop`，支持 `repeat_count`（0=无限）与 `repeat_interval`
- 到达判定：move_base action + TF 距离双重校验；到位后先原地转向，再并行执行讲解与手臂/舞蹈
- 安全：TF 丢失 >2 s 暂停并告警，恢复后自动继续；8 s 无位移 → 清 costmap + 重发目标 →
  仍失败则语音提示并跳过；舞蹈中收到停止会先退出舞蹈 FSM（501）再停
- `--dry-run`：完整跑状态机但不发 goal、不发 DDS 运动指令，用于部署验收

暂停/继续的语义：导航中暂停会取消目标并停底盘；讲解中暂停会**立即中断讲解并进入 paused**
（不等 TTS 播完），继续时重播该站讲解，避免“暂停后继续按钮长时间不可点”。

### 3. 运控（MPC）
- 删除 `/move_base/GlobalPlanner/plan` 门控（它会阻断到位旋转与手动接管）。
- 新增 `/cmd_vel` 超时看门狗：0.5 s 无指令先减速，0.3 s 后 `StopMove` 并**静默**，
  不再持续发 Move(0,0,0)，因此不与建图/摇杆手动控制抢底盘。
- 新增 `/mpc_enable`（Bool）启停；安全上限 vx 0.9 / vy 0.4 / wz 1.2。
- 启动前用 `rosgraph` 等待 ROS master，未注册则退出码 2，避免“进程活着但不转发 /cmd_vel”
  的僵尸 MPC（必须先启动导航，再启动运控）。

### 4. Web 控制台
- 路径点“重录”、编辑器“用当前位置重录”；已保存路径显示地图名，地图不匹配时 409 拦截（可 `force`）。
- 导览控制条：暂停 / 继续 / 跳过讲解 / 停止；进度条（状态、第 i/N 站、距离、圈数）；
  执行次数 / 圈间隔 / 限速 / 模拟执行开关。
- 修复前端事件监听在 `socket` 赋值前注册、以及每次重连重复绑定（曾累积 29 份）的问题。
- 修复 `odom_sub` 局部变量被 GC 导致的 DDS 回调 SEGV；`ChannelFactoryInitialize` 加锁。

### 5. 展厅讲解的 TTS
使用 **G1 机身内置 TTS**：`AudioClient.TtsMaker(text, speaker_id=0)`（DDS `voice` 服务），
音量设为 100。不是 Go2 参考项目的 edge-tts，也不是小智/小野云端语音。文本来自路径点的
`say_texts`，多条顺序播放，按字数估算等待时长（0.195 s/字）。

## 四、部署与回滚

```bash
# 把本目录拷到机器人后（例如 /home/unitree/nav_tour）
cd nav_tour
./deploy_nav_tour.sh          # 自动备份到 /home/unitree/backup/nav_tour_<时间戳>/
sudo bash rollback_nav_tour.sh
```

部署后重启了 `web_arm_control`，需重新“启动导航 → 重定位 → 启动运动控制”再执行路径。

## 五、已知限制

- FastLIO 静止时仍有约 ±0.13~0.16 m（跨度约 0.5 m）的位姿抖动，会影响 TEB 的目标距离判断；
  频繁出现“8 s 无位移”时建议重新重定位并确认 RViz 贴合度。
- 导航/建图停止后必须重新重定位，否则位置为原点默认值。
- `/api/start_exhibition`（一键展览，`multi_nav_hys.py` 硬编码站点）保留原逻辑，仅停止改为优雅停止。
- TEB 限速通过 dynamic_reconfigure 在导览启动时下发；参数服务不可用时回退 YAML 值。
