#!/bin/bash
# 回滚 G1 导航 / 展览与巡逻优化（nav_tour）
#
# 默认使用最新备份：/home/unitree/backup/nav_tour_<时间戳>
# 也可显式指定：sudo bash rollback_nav_tour.sh /home/unitree/backup/nav_tour_20261127
set -e

BACKUP="${1:-$(ls -dt /home/unitree/backup/nav_tour_* 2>/dev/null | head -1)}"
WEB=/home/unitree/tang/WK/unitree_sdk2_python/example/g1/high_level/web_arm_control
HIGH=/home/unitree/tang/WK/unitree_sdk2_python/example/g1/high_level
NAV=/home/unitree/tang/WK/G1Nav2D

if [ -z "$BACKUP" ] || [ ! -d "$BACKUP" ]; then
  echo "未找到备份目录，请显式指定：sudo bash rollback_nav_tour.sh <backup_dir>"
  exit 1
fi
echo "使用备份: $BACKUP"

echo "== 1/4 停止导览 / 导航 / 运控 =="
curl -s -m 10 -X POST http://127.0.0.1:5000/api/exhibition/stop_running_path \
  -H 'Content-Type: application/json' -d '{}' >/dev/null 2>&1 || true
curl -s -m 25 -X POST http://127.0.0.1:5000/api/stop_navigation \
  -H 'Content-Type: application/json' -d '{}' >/dev/null 2>&1 || true
curl -s -m 10 -X POST http://127.0.0.1:5000/api/toggle_loco \
  -H 'Content-Type: application/json' -d '{}' >/dev/null 2>&1 || true

echo "== 2/4 恢复备份文件 =="
for pair in \
  "app.py|$WEB/app.py" \
  "index.html|$WEB/templates/index.html" \
  "g1_control_mpc_stable_fast.py|$HIGH/g1_control_mpc_stable_fast.py" \
  "costmap_params.yaml|$NAV/src/movebase/param/costmap_params.yaml" \
  "teb_local_planner_params.yaml|$NAV/src/movebase/param/teb_local_planner_params.yaml" \
  "move_base_params.yaml|$NAV/src/movebase/param/move_base_params.yaml" \
  "navigation.launch|$NAV/src/fastlio2/launch/navigation.launch" \
  "move_base.launch|$NAV/src/movebase/launch/move_base.launch"; do
  src="$BACKUP/${pair%%|*}"; dst="${pair##*|}"
  if [ -f "$src" ]; then cp -a "$src" "$dst"; echo "恢复 $dst"; fi
done

echo "== 3/4 移除本次新增文件 =="
rm -f "$HIGH/exhibition_tour_runner.py"
rm -f "$NAV/src/movebase/launch/livox_scan.launch"
rm -rf /home/unitree/tang/exhibition_paths/_runtime

echo "== 4/4 重启 Web 服务 =="
sudo systemctl restart web_arm_control
sleep 8
systemctl is-active web_arm_control
curl -s --max-time 5 http://127.0.0.1:5000/api/health || true
echo
echo "回滚完成。若 Web 服务未启动，请检查 journalctl -u web_arm_control -n 50"
