#!/bin/bash
# 部署 G1 导航 / 展览与巡逻优化（nav_tour）
#
# 用法（在机器人上执行，或从本仓库目录执行）：
#   cd nav_tour && ./deploy_nav_tour.sh
#
# 会先把现有文件备份到 /home/unitree/backup/nav_tour_<时间戳>/，再覆盖部署。
set -e

ROOT="$(cd "$(dirname "$0")" && pwd)"
HIGH=/home/unitree/tang/WK/unitree_sdk2_python/example/g1/high_level
WEB=$HIGH/web_arm_control
NAV=/home/unitree/tang/WK/G1Nav2D
STAMP=$(date +%Y%m%d_%H%M%S)
BACKUP=/home/unitree/backup/nav_tour_$STAMP

echo "== 0/5 备份到 $BACKUP =="
mkdir -p "$BACKUP"
for f in \
  "$WEB/app.py" \
  "$WEB/templates/index.html" \
  "$HIGH/g1_control_mpc_stable_fast.py" \
  "$NAV/src/movebase/param/costmap_params.yaml" \
  "$NAV/src/movebase/param/teb_local_planner_params.yaml" \
  "$NAV/src/movebase/param/move_base_params.yaml" \
  "$NAV/src/fastlio2/launch/navigation.launch" \
  "$NAV/src/movebase/launch/move_base.launch"; do
  [ -f "$f" ] && cp -a "$f" "$BACKUP/$(basename "$f")" || true
done
echo "备份完成"

echo "== 1/5 停止导览 / 导航 / 运控 =="
curl -s -m 10 -X POST http://127.0.0.1:5000/api/exhibition/stop_running_path \
  -H 'Content-Type: application/json' -d '{}' >/dev/null 2>&1 || true
curl -s -m 25 -X POST http://127.0.0.1:5000/api/stop_navigation \
  -H 'Content-Type: application/json' -d '{}' >/dev/null 2>&1 || true
curl -s -m 10 -X POST http://127.0.0.1:5000/api/toggle_loco \
  -H 'Content-Type: application/json' -d '{}' >/dev/null 2>&1 || true

echo "== 2/5 部署高阶层（导览执行器 / MPC） =="
install -m 0644 "$ROOT/high_level/exhibition_tour_runner.py"        "$HIGH/exhibition_tour_runner.py"
install -m 0755 "$ROOT/high_level/g1_control_mpc_stable_fast.py"    "$HIGH/g1_control_mpc_stable_fast.py"

echo "== 3/5 部署导航参数与 launch =="
install -m 0644 "$ROOT/config/costmap_params.yaml"                  "$NAV/src/movebase/param/costmap_params.yaml"
install -m 0644 "$ROOT/config/teb_local_planner_params.yaml"        "$NAV/src/movebase/param/teb_local_planner_params.yaml"
install -m 0644 "$ROOT/config/move_base_params.yaml"                "$NAV/src/movebase/param/move_base_params.yaml"
install -m 0644 "$ROOT/launch/navigation.launch"                    "$NAV/src/fastlio2/launch/navigation.launch"
install -m 0644 "$ROOT/launch/move_base.launch"                     "$NAV/src/movebase/launch/move_base.launch"
install -m 0644 "$ROOT/launch/livox_scan.launch"                    "$NAV/src/movebase/launch/livox_scan.launch"

echo "== 4/5 可选：更新 Web 控制台（若本次一并修改了 app.py/index.html） =="
if [ -f "$ROOT/../web_arm_control/app.py" ]; then
  install -m 0644 "$ROOT/../web_arm_control/app.py"                 "$WEB/app.py"
fi
if [ -f "$ROOT/../web_arm_control/templates/index.html" ]; then
  install -m 0644 "$ROOT/../web_arm_control/templates/index.html"   "$WEB/templates/index.html"
fi

echo "== 5/5 语法检查 + 重启服务 =="
python3.8 -m py_compile "$WEB/app.py" && echo "app.py OK"
python3.9 -m py_compile "$HIGH/exhibition_tour_runner.py" && echo "runner OK"
python3.9 -m py_compile "$HIGH/g1_control_mpc_stable_fast.py" && echo "mpc OK"

sudo systemctl restart web_arm_control
sleep 8
systemctl is-active web_arm_control
curl -s --max-time 5 http://127.0.0.1:5000/api/health || true
echo
echo "部署完成。备份: $BACKUP"
echo "回滚: sudo bash $(dirname "$0")/rollback_nav_tour.sh"
