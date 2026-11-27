#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
import sys
import time
import json
import math
import subprocess
import threading
import logging
import signal

# ===== 修复：禁用 apport 错误报告（它尝试 import apt 会触发段错误）=====
# systemd 环境下 Python 异常时会调用 sys.excepthook → apport → apt → SEGV
# 替换 excepthook 为简单版本，避免触发 apt
def _simple_excepthook(type, value, tb):
    import traceback
    traceback.print_exception(type, value, tb)
sys.excepthook = _simple_excepthook

from flask import Flask, render_template, request, jsonify, Response
from flask_socketio import SocketIO, emit

sys.path.append('/home/unitree/tang/WK/unitree_sdk2_python')

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.g1.arm.g1_arm_action_client import G1ArmActionClient, action_map
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import BmsState_
from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_
from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_, WirelessController_
from unitree_sdk2py.core.channel import ChannelPublisher

log = logging.getLogger('werkzeug')
log.setLevel(logging.WARNING)

# 屏蔽 DDS Reader 的 take sample error 日志（机器人未连接时持续刷屏到 stderr）
class _FilteredStream:
    """包装 stdout/stderr，过滤掉 DDS 刷屏日志"""
    def __init__(self, original):
        self._original = original
        self._buf = ""

    def write(self, data):
        if 'Reader' in data and ('take sample' in data or 'sample error' in data.lower()):
            return  # 静默丢弃
        self._buf += data
        self._original.write(data)

    def flush(self):
        self._original.flush()

    # 兼容属性
    @property
    def encoding(self): return getattr(self._original, 'encoding', 'utf-8')
    @property
    def errors(self): return getattr(self._original, 'errors', 'strict')
    def fileno(self): return self._original.fileno()
    def isatty(self): return self._original.isatty()
    def __getattr__(self, name): return getattr(self._original, name)

import sys
sys.stdout = _FilteredStream(sys.stdout)
sys.stderr = _FilteredStream(sys.stderr)

class PollingFilter(logging.Filter):
    def filter(self, record):
        msg = record.getMessage()
        if '/api/get_velocity' in msg or '/api/status' in msg:
            return False
        if 'Reader' in msg and 'take sample error' in msg:
            return False
        return True

log.addFilter(PollingFilter())

app = Flask(__name__)
app.config['SECRET_KEY'] = 'secret!'
socketio = SocketIO(app, cors_allowed_origins="*", async_mode='threading')

# ===== 全局异常处理器：确保所有错误返回 JSON，而不是 HTML =====
@app.errorhandler(500)
def internal_error(error):
    return jsonify({'success': False, 'message': f'服务器内部错误: {str(error)}'}), 500

@app.errorhandler(Exception)
def handle_exception(e):
    return jsonify({'success': False, 'message': f'异常: {str(e)}'}), 500

# 初始化全局变量
arm_client = None
initialized = False
current_action = None
action_lock = threading.Lock()

# 导航相关全局变量
navigation_running = False
navigation_process = None
rviz_process = None
rviz_streaming = False
vnc_process = None

# 展览与巡逻功能模块全局变量
recorded_points = []
websockify_process = None
VNC_DISPLAY = ':2'
VNC_PORT = 5902
WEBSOCKIFY_PORT = 6080
NOVNC_PATH = '/home/unitree/tang/noVNC'

# 运动控制相关全局变量
loco_running = False
loco_process = None
loco_log_thread = None
loco_log_buffer = []  # 日志缓冲区，保存最近的日志

# 小野AI相关全局变量
xiaoye_running = False
xiaoye_process = None

# 人脸识别模块 (g1_face_greet.py 子进程)
face_greet_running = False
face_greet_process = None
face_greet_log_thread = None
face_greet_log_buffer = []
FACE_GREET_SCRIPT = '/home/unitree/tang/WK/unitree_sdk2_python/example/g1/high_level/g1_face_greet.py'

# 手势识别模块 (g1_gesture_control.py 子进程)
gesture_control_running = False
gesture_control_process = None
gesture_control_log_thread = None
gesture_control_log_buffer = []
GESTURE_CONTROL_SCRIPT = '/home/unitree/tang/WK/unitree_sdk2_python/example/g1/high_level/g1_gesture_control.py'

# 展览导航相关全局变量
exhibition_running = False
exhibition_process = None
exhibition_mode = None  # 'runner'（路径执行器）| 'legacy'（multi_nav_hys 一键展览）

# 展览路径编辑相关全局变量
current_editing_path = []  # 当前正在编辑的路径点列表
EXHIBITION_PATH_DIR = '/home/unitree/tang/exhibition_paths'  # 路径保存目录
current_editing_path_name = None
current_editing_path_filename = None

# 导览执行器（scan 风格状态机）相关
TOUR_RUNTIME_DIR = '/home/unitree/tang/exhibition_paths/_runtime'
TOUR_CMD_FILE = os.path.join(TOUR_RUNTIME_DIR, 'cmd.json')
TOUR_STATUS_FILE = os.path.join(TOUR_RUNTIME_DIR, 'status.json')
TOUR_LOG_FILE = os.path.join(TOUR_RUNTIME_DIR, 'runner.log')
TOUR_RUNNER_SCRIPT = '/home/unitree/tang/WK/unitree_sdk2_python/example/g1/high_level/exhibition_tour_runner.py'
NAV_LOG_FILE = '/home/unitree/tang/navigation.log'
G1NAV_DIR = os.path.expanduser('~/tang/WK/G1Nav2D')
STATE_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'web_arm_control_state.json')
tour_cmd_seq = 0
tour_status_cache = {}
tour_monitor_started = False
tour_log_handle = None
navigation_log_handle = None

# 舞蹈目录：id -> {"name": 中文名, "keys": [按键名...], "default_duration": 秒}
# 按键名对应虚拟遥控器键位 (R1/L1/Start/Select/R2/L2/A/B/X/Y/Up/Right/Down/Left)
# 舞蹈为两段式：先 SetFsmId(503) 进入舞蹈模式，再按组合键触发具体舞种；跳完发紧急中断并 SetFsmId(501) 恢复走路
DANCE_CATALOG = {
    "kungfu":  {"name": "功夫",    "keys": ["R1", "Select"], "default_duration": 15},
    "dance1":  {"name": "舞蹈1",   "keys": ["R1", "Up"],     "default_duration": 15},
    "dance2":  {"name": "舞蹈2",   "keys": ["R1", "Left"],   "default_duration": 15},
    "dance3":  {"name": "舞蹈3",   "keys": ["R1", "Right"],  "default_duration": 15},
    "mech3":   {"name": "机械舞3", "keys": ["R1", "Down"],   "default_duration": 15},
    "jkd":     {"name": "截拳道",  "keys": ["R2", "Up"],     "default_duration": 15},
    "twist":   {"name": "扭扭舞",  "keys": ["R2", "Left"],   "default_duration": 15},
    "mech1":   {"name": "机械舞1", "keys": ["L1", "X"],      "default_duration": 15},
    "mech4":   {"name": "机械舞4", "keys": ["L1", "Y"],      "default_duration": 15},
    "ballet":  {"name": "芭蕾",    "keys": ["L1", "A"],      "default_duration": 15},
}

# 建图功能相关全局变量
mapping_running = False
mapping_process = None

# 地图管理相关全局变量
selected_map = None  # 当前选中的导航地图（不含路径，只有文件名如 "mymap"）

# 地图原点缓存（启动时自动从yaml文件动态加载）
MAP_ORIGINS = {}
MAP_DIR = '/home/unitree/tang/map'

# PCD 点云地图目录（每个地图可以有自己的 PCD 文件）
PCD_DIR = os.path.expanduser('~/tang/WK/G1Nav2D/src/fastlio2/PCD')

def _stopmove_now(tag="stop"):
    """立即向宇树底盘发送 StopMove，退出行走步态。"""
    try:
        if initialized and loco_client is not None:
            loco_client.StopMove()
            print(f"[STOP] StopMove sent: {tag}")
            return True
    except Exception as e:
        print(f"[STOP] StopMove failed ({tag}): {e}")
    return False

def _cancel_move_base_goal_and_zero_cmd():
    """取消 move_base 全部目标，并向 /cmd_vel 发一条零速，防止 MPC 继续使用旧目标。"""
    try:
        g1nav_dir = os.path.expanduser('~/tang/WK/G1Nav2D')
        env = os.environ.copy()
        env['ROS_MASTER_URI'] = 'http://localhost:11311'
        goid = "{header: {stamp: {secs: 0, nsecs: 0}, frame_id: ''}, goal_id: {stamp: {secs: 0, nsecs: 0}, id: ''}}"
        twist = "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
        cmd = (
            f"source {g1nav_dir}/devel/setup.bash >/dev/null 2>&1; "
            f"timeout 2 rostopic pub -1 /move_base/cancel actionlib_msgs/GoalID \"{goid}\" >/dev/null 2>&1; "
            f"timeout 2 rostopic pub -1 /cmd_vel geometry_msgs/Twist \"{twist}\" >/dev/null 2>&1"
        )
        subprocess.run(['bash', '-c', cmd], env=env, timeout=6, capture_output=True)
        print("[STOP] move_base cancel + zero cmd_vel sent")
    except Exception as e:
        print(f"[STOP] cancel/zero failed: {e}")


def _cancel_move_base_goal_and_zero_cmd_async():
    """异步取消目标/零速，用于急停/接管，避免阻塞响应。"""
    try:
        env = os.environ.copy()
        env['ROS_MASTER_URI'] = 'http://localhost:11311'
        goid = "{header: {stamp: {secs: 0, nsecs: 0}, frame_id: ''}, goal_id: {stamp: {secs: 0, nsecs: 0}, id: ''}}"
        twist = "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
        cmd = (
            f"source {G1NAV_DIR}/devel/setup.bash >/dev/null 2>&1; "
            f"timeout 2 rostopic pub -1 /move_base/cancel actionlib_msgs/GoalID \"{goid}\" >/dev/null 2>&1; "
            f"timeout 2 rostopic pub -1 /cmd_vel geometry_msgs/Twist \"{twist}\" >/dev/null 2>&1"
        )
        subprocess.Popen(
            ['bash', '-c', cmd], env=env,
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            start_new_session=True
        )
        print("[STOP] async cancel + zero dispatched")
        return True
    except Exception as e:
        print(f"[STOP] async cancel/zero failed: {e}")
        return False

def _hard_stop_path(tag="stop_path"):
    """用户按下停止时：先禁用 MPC，再停底盘、取消目标/零速，最后再停一次底盘。"""
    _set_mpc_enabled(False)
    _stopmove_now(tag)
    _cancel_move_base_goal_and_zero_cmd()
    _stopmove_now(tag + "-post")

# ==================== 导览执行器 / 导航生命周期辅助 ====================

def _read_json_file(path):
    try:
        with open(path, 'r', encoding='utf-8') as f:
            return json.load(f)
    except Exception:
        return None


def _write_json_atomic(path, payload):
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        tmp = path + '.tmp'
        with open(tmp, 'w', encoding='utf-8') as f:
            json.dump(payload, f, ensure_ascii=False, indent=2)
        os.replace(tmp, path)
        return True
    except Exception as e:
        print(f"[JSON] 写入失败 {path}: {e}")
        return False


def _ros_bash(cmd, timeout=8):
    env = os.environ.copy()
    env['ROS_MASTER_URI'] = 'http://localhost:11311'
    return subprocess.run(
        ['bash', '-c', f"source {G1NAV_DIR}/devel/setup.bash >/dev/null 2>&1; {cmd}"],
        env=env, capture_output=True, text=True, timeout=timeout
    )


def _set_mpc_enabled(enabled):
    """通过 /mpc_enable 让 MPC 立即停止跟随（False 时保持静默，交给手动控制）。"""
    msg = 'true' if enabled else 'false'
    try:
        res = _ros_bash(
            f'timeout 1.5 rostopic pub -1 /mpc_enable std_msgs/Bool "{{data: {msg}}}"',
            timeout=4
        )
        print(f"[MPC] enable={enabled} rc={res.returncode}")
        return res.returncode == 0
    except Exception as e:
        print(f"[MPC] enable={enabled} failed: {e}")
        return False


def _set_mpc_enabled_async(enabled):
    """异步发布 /mpc_enable，用于急停/摇杆接管，避免阻塞 StopMove。"""
    msg = 'true' if enabled else 'false'
    env = os.environ.copy()
    env['ROS_MASTER_URI'] = 'http://localhost:11311'
    cmd = (
        f"source {G1NAV_DIR}/devel/setup.bash >/dev/null 2>&1; "
        f"timeout 1.5 rostopic pub -1 /mpc_enable std_msgs/Bool \"{{data: {msg}}}\""
    )
    try:
        subprocess.Popen(
            ['bash', '-c', cmd], env=env,
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            start_new_session=True
        )
        print(f"[MPC] async enable={enabled}")
        return True
    except Exception as e:
        print(f"[MPC] async enable={enabled} failed: {e}")
        return False


def _capture_current_pose():
    """用 TF map->base_link 读取当前位置；失败时抛出 RuntimeError。"""
    import re
    if not navigation_running:
        raise RuntimeError('请先启动导航功能')
    try:
        res = _ros_bash('timeout 2 rosrun tf tf_echo map base_link 2>&1', timeout=6)
    except Exception as e:
        raise RuntimeError(f'获取位置超时: {e}')
    out = res.stdout or ''
    if 'Translation' not in out:
        raise RuntimeError('无法从TF获取位置，请确保导航已启动且定位正常')
    match = re.search(r'Translation:\s*\[([-\d.]+),\s*([-\d.]+),\s*([-\d.]+)\]', out)
    if not match:
        raise RuntimeError('无法解析TF位置数据')
    x = float(match.group(1))
    y = float(match.group(2))
    yaw = 0.0
    rot = re.search(
        r'Rotation.*?Quaternion\s*\[([-\d.]+),\s*([-\d.]+),\s*([-\d.]+),\s*([-\d.]+)\]',
        out, re.DOTALL
    )
    if rot:
        qx, qy, qz, qw = [float(v) for v in rot.groups()]
        yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return {'x': x, 'y': y, 'yaw': yaw}


def _normalize_waypoints(waypoints):
    """补齐 task/dance/say 字段，过滤非法坐标，供 runner 使用。"""
    out = []
    for wp in waypoints or []:
        if not isinstance(wp, dict):
            continue
        try:
            x = float(wp.get('x'))
            y = float(wp.get('y'))
            yaw = float(wp.get('yaw', 0.0))
        except (TypeError, ValueError):
            continue
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(yaw)):
            continue
        say_texts = wp.get('say_texts')
        if isinstance(say_texts, str):
            say_texts = [say_texts]
        if not say_texts and wp.get('say_text'):
            say_texts = [wp.get('say_text')]
        say_texts = [str(t) for t in (say_texts or []) if str(t).strip()]
        task_type = wp.get('task_type', 'arm') or 'arm'
        dance_id = str(wp.get('dance_id', '') or '')
        dance_keys = wp.get('dance_keys') or DANCE_CATALOG.get(dance_id, {}).get('keys', [])
        dance_duration = float(wp.get(
            'dance_duration',
            DANCE_CATALOG.get(dance_id, {}).get('default_duration', 15)
        ))
        try:
            action_id = int(wp.get('action_id', 25))
        except (TypeError, ValueError):
            action_id = 25
        out.append({
            'id': len(out) + 1,
            'x': x, 'y': y, 'yaw': yaw,
            'action_id': action_id,
            'say_texts': say_texts,
            'task_type': task_type,
            'dance_id': dance_id,
            'dance_keys': dance_keys,
            'dance_duration': dance_duration,
        })
    return out


def _save_selected_map_state():
    _write_json_atomic(STATE_FILE, {
        'selected_map': selected_map,
        'updated_at': time.strftime('%Y-%m-%d %H:%M:%S'),
    })


def _load_selected_map_state():
    global selected_map
    data = _read_json_file(STATE_FILE) or {}
    name = data.get('selected_map')
    if name and os.path.exists(os.path.join(MAP_DIR, f'{name}.yaml')):
        selected_map = name
        print(f"[MAP] 已恢复上次选择的地图: {name}")
    elif name:
        print(f"[MAP] 上次选择的地图已不存在，忽略: {name}")


def _path_map_mismatch(path_data):
    path_map = (path_data or {}).get('map_name')
    if path_map and selected_map and path_map != selected_map:
        return f'路径记录在地图 [{path_map}]，当前选中 [{selected_map}]'
    return None


def _save_exhibition_path_file(filename, name, waypoints, map_name=None):
    os.makedirs(EXHIBITION_PATH_DIR, exist_ok=True)
    file_path = os.path.join(EXHIBITION_PATH_DIR, filename)
    created = time.strftime('%Y-%m-%d %H:%M:%S')
    if os.path.exists(file_path):
        old = _read_json_file(file_path) or {}
        created = old.get('created_time', created)
    path_data = {
        'name': name or os.path.splitext(filename)[0],
        'created_time': created,
        'updated_time': time.strftime('%Y-%m-%d %H:%M:%S'),
        'map_name': map_name if map_name is not None else selected_map,
        'map_origin': MAP_ORIGINS.get(selected_map),
        'waypoints': waypoints,
        'total_waypoints': len(waypoints),
    }
    _write_json_atomic(file_path, path_data)
    return file_path, path_data


def _tour_write_cmd(cmd, payload=None):
    global tour_cmd_seq
    tour_cmd_seq += 1
    data = {'seq': tour_cmd_seq, 'cmd': cmd, 'ts': time.time()}
    if payload:
        data.update(payload)
    ok = _write_json_atomic(TOUR_CMD_FILE, data)
    return tour_cmd_seq if ok else None


def _tour_read_status():
    global tour_status_cache
    status = _read_json_file(TOUR_STATUS_FILE)
    if isinstance(status, dict):
        tour_status_cache = status
    return status


def _tour_runner_active():
    return exhibition_running and exhibition_mode == 'runner'


def _terminate_process_group(proc, timeout=8):
    if proc is None:
        return True
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGINT)
    except Exception:
        try:
            proc.terminate()
        except Exception:
            pass
    try:
        proc.wait(timeout=timeout)
        return True
    except Exception:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        except Exception:
            try:
                proc.kill()
            except Exception:
                pass
        return False


NAV_NODE_PATTERNS = [
    'navigation.launch', 'move_base', 'rviz', 'rosmaster', 'roscore', 'rosout',
    'tf2_ros.*buffer_server', 'robot_state_publisher',
    'localizer_node', 'livox_ros_driver2_node', 'slam_reloc.py',
    'downsample_pointcloud', 'body2any_pointcloud', 'velocity_smoother_ema',
    'costmap_clear', 'pointcloud_to_laserscan_node', 'livox_to_scan',
    'map_server.*map_2d', 'camera_nodelet_manager', 'openni2',
    '/body /base_link', '/slam_odom /odom',
]

MAPPING_NODE_PATTERNS = [
    'mapping.launch', 'map_builder_node', 'octomap_server',
    'livox_ros_driver2_node', 'livox_lidar_publisher2',
    'map_server', 'rviz', 'rosmaster', 'roscore', 'rosout',
    'tf2_ros.*buffer_server', 'robot_state_publisher',
]


def _cleanup_nav_nodes():
    """只清理导航链路节点；建图/语音/蓝牙等其他服务不在此列表。"""
    for pattern in NAV_NODE_PATTERNS:
        subprocess.run(['pkill', '-9', '-f', pattern], capture_output=True)
    time.sleep(0.5)


def _check_scan_publishers():
    try:
        res = _ros_bash('timeout 3 rostopic info /scan 2>&1', timeout=5)
        out = res.stdout or ''
        if 'Publishers:' not in out:
            return False, out.strip()[:200]
        pub_part = out.split('Publishers:', 1)[1].split('Subscribers:', 1)[0]
        return pub_part.strip().count('*') > 0, pub_part.strip()[:200]
    except Exception as e:
        return False, str(e)


MPC_NODE_NAME = '/unitree_mpc_controller'


def _ros_node_registered(name=MPC_NODE_NAME):
    """检查节点是否真正注册到 ROS master。

    进程活着但没注册（例如在导航/rosmaster 启动之前就启动 MPC），
    MPC 会完全脱离 ROS 图：界面显示运控运行中，但 /cmd_vel 无人转发。
    """
    try:
        res = _ros_bash('timeout 4 rosnode list 2>&1', timeout=8)
        return name in (res.stdout or '')
    except Exception:
        return False


def _wait_node_registered(name=MPC_NODE_NAME, timeout=6.0):
    deadline = time.time() + timeout
    while time.time() < deadline:
        if _ros_node_registered(name):
            return True
        time.sleep(1.0)
    return False


def _stop_legacy_exhibition(reason='停止一键展览'):
    global exhibition_running, exhibition_process, exhibition_mode
    _hard_stop_path(reason)
    subprocess.run(['pkill', '-9', '-f', 'multi_nav_hys'], capture_output=True)
    subprocess.run(['pkill', '-9', '-f', 'multi_waypoint_nav'], capture_output=True)
    subprocess.run(['pkill', '-9', '-f', 'python3.9.*multi_nav'], capture_output=True)
    if exhibition_process:
        try:
            exhibition_process.kill()
        except Exception:
            pass
    exhibition_process = None
    exhibition_running = False
    exhibition_mode = None
    socketio.emit('exhibition_status', {'status': 'stopped', 'message': reason})
    return True


def _stop_tour_runner(reason='停止导览', graceful_wait=2.5, fast=False):
    """scan 风格停止：先发 stop 让执行器取消目标/停底盘，再兜底终止。

    执行器收到 stop 后自己会 cancel goal + 零速 + StopMove + mpc_enable False，
    因此这里不再同步等待 ROS CLI（否则停止接口会在 5s 以上）；
    额外兜底全部异步派发，保证接口亚秒级返回。
    """
    global exhibition_running, exhibition_process, exhibition_mode
    if exhibition_mode == 'legacy':
        return _stop_legacy_exhibition(reason)
    proc = exhibition_process
    if exhibition_mode == 'runner':
        _tour_write_cmd('stop')
        deadline = time.time() + (0.8 if fast else graceful_wait)
        while time.time() < deadline:
            status = _tour_read_status() or {}
            if status.get('state') in ('stopped', 'done', 'error'):
                break
            if proc is not None and proc.poll() is not None:
                break
            time.sleep(0.1)
        _cancel_move_base_goal_and_zero_cmd_async()
    if proc is not None and proc.poll() is None:
        try:
            proc.terminate()
            time.sleep(0.2 if fast else 0.3)
            if proc.poll() is None:
                proc.kill()
        except Exception:
            pass
    subprocess.run(['pkill', '-9', '-f', 'exhibition_tour_runner.py'], capture_output=True)
    exhibition_process = None
    exhibition_running = False
    exhibition_mode = None
    if initialized and loco_client is not None:
        try:
            loco_client.StopMove()
        except Exception:
            pass
    socketio.emit('exhibition_status', {'status': 'stopped', 'message': reason})
    return True


def _start_tour_monitor():
    global tour_monitor_started
    if tour_monitor_started:
        return
    tour_monitor_started = True
    threading.Thread(target=_tour_monitor_loop, daemon=True).start()


def _tour_monitor_loop():
    """监控导览执行器：推送进度、复位 exhibition_running、上报异常退出。"""
    global exhibition_running, exhibition_process, exhibition_mode, tour_status_cache
    last_sig = None
    last_progress_emit = 0.0
    while True:
        try:
            status = _read_json_file(TOUR_STATUS_FILE)
            if exhibition_mode == 'runner' and status:
                tour_status_cache = status
                sig = (status.get('state'), status.get('idx'),
                       status.get('message'), status.get('distance'))
                now = time.time()
                if sig != last_sig or now - last_progress_emit > 1.0:
                    last_sig = sig
                    last_progress_emit = now
                    socketio.emit('exhibition_progress', status)
                state = status.get('state')
                if state in ('done', 'stopped', 'error') and exhibition_running:
                    exhibition_running = False
                    socketio.emit('exhibition_status', {
                        'status': 'completed' if state == 'done' else (
                            'stopped' if state == 'stopped' else 'error'),
                        'state': state,
                        'message': status.get('message', ''),
                    })
            if exhibition_process is not None and exhibition_process.poll() is not None:
                rc = exhibition_process.returncode
                if exhibition_mode == 'runner':
                    state = (tour_status_cache or {}).get('state')
                    if exhibition_running and state not in ('done', 'stopped', 'error'):
                        exhibition_running = False
                        socketio.emit('exhibition_status', {
                            'status': 'error',
                            'message': f'导览执行器异常退出 (rc={rc})'
                        })
                elif exhibition_mode == 'legacy' and exhibition_running:
                    exhibition_running = False
                    socketio.emit('exhibition_status', {
                        'status': 'completed',
                        'message': '一键展览已结束'
                    })
                exhibition_process = None
                exhibition_mode = None
            elif exhibition_process is None and exhibition_mode is not None and not exhibition_running:
                exhibition_mode = None
            time.sleep(0.4)
        except Exception as e:
            print(f"[TOUR] monitor error: {e}")
            time.sleep(1)


def _load_map_origins_from_yaml():
    """启动时扫描地图目录，从所有.yaml文件动态加载origin"""
    global MAP_ORIGINS
    import re
    import os
    
    MAP_ORIGINS = {}
    
    if not os.path.exists(MAP_DIR):
        print(f"[MAP] ⚠️ 地图目录不存在: {MAP_DIR}")
        return
    
    try:
        for filename in os.listdir(MAP_DIR):
            if filename.endswith('.yaml'):
                map_name = filename.replace('.yaml', '')
                yaml_path = os.path.join(MAP_DIR, filename)
                
                try:
                    with open(yaml_path, 'r') as f:
                        content = f.read()
                    
                    match = re.search(r'origin:\s*\[([-\d.]+),\s*([-\d.]+)', content)
                    if match:
                        origin_x = float(match.group(1))
                        origin_y = float(match.group(2))
                        MAP_ORIGINS[map_name] = {
                            'x': origin_x,
                            'y': origin_y,
                            'desc': f'{map_name} (从{filename}读取)',
                            'source': yaml_path
                        }
                        print(f"[MAP] ✅ 加载 [{map_name}] 原点: ({origin_x:.3f}, {origin_y:.3f})")
                    else:
                        print(f"[MAP] ⚠️ 无法解析 {filename} 的origin")
                except Exception as e:
                    print(f"[MAP] ❌ 读取 {filename} 失败: {e}")
        
        print(f"[MAP] 📋 共加载 {len(MAP_ORIGINS)} 个地图原点配置")
        
    except Exception as e:
        print(f"[MAP] ❌ 扫描地图目录失败: {e}")

def get_pcd_path_for_map(map_name):
    """
    根据地图名称自动选择对应的 PCD 文件
    
    PCD 文件查找优先级：
    1. {map_name}.pcd （地图专用 PCD 文件）⭐ 最优先
    2. map.pcd （默认/通用 PCD 文件）⭐ 备选
    
    Args:
        map_name: 地图名称（如 "mymap", "zhanting3"）
    
    Returns:
        pcd_path: PCD 文件的完整路径
        source_type: "specific" | "default" | "missing"
        message: 描述信息
    """
    if not map_name:
        return None, None, "未指定地图"
    
    # 优先级 1：查找地图专用的 PCD 文件（如 mymap.pcd, zhanting3.pcd）
    specific_pcd = os.path.join(PCD_DIR, f'{map_name}.pcd')
    if os.path.exists(specific_pcd):
        file_size = os.path.getsize(specific_pcd) / (1024 * 1024)  # MB
        print(f"[PCD] ✅ 使用专用文件: {map_name}.pcd ({file_size:.2f} MB)")
        return specific_pcd, 'specific', f'使用 [{map_name}] 专用 PCD'
    
    # 优先级 2：回退到默认的 map.pcd
    default_pcd = os.path.join(PCD_DIR, 'map.pcd')
    if os.path.exists(default_pcd):
        file_size = os.path.getsize(default_pcd) / (1024 * 1024)  # MB
        print(f"[PCD] ⚠️ 回退到默认: map.pcd ({file_size:.2f} MB) - 建议为 [{map_name}] 创建专用 PCD")
        return default_pcd, 'default', f'回退到默认 map.pcd（建议创建 {map_name}.pcd）'
    
    # 优先级 3：都没有找到
    print(f"[PCD] ❌ 未找到任何 PCD 文件！目录: {PCD_DIR}")
    return default_pcd, 'missing', f'⚠️ PCD 文件不存在！请先建图保存点云'

def check_pcd_file_valid(pcd_path, map_name=None):
    """
    检查 PCD 文件是否有效
    
    Args:
        pcd_path: PCD 文件路径
        map_name: 关联的地图名称（可选）
    
    Returns:
        (is_valid, error_message)
    """
    if not pcd_path or not os.path.exists(pcd_path):
        return False, f"PCD 文件不存在: {pcd_path}"
    
    file_size = os.path.getsize(pcd_path)
    min_valid_size = 10 * 1024  # 至少 10KB 才是有效 PCD
    
    if file_size < min_valid_size:
        return False, f"PCD 文件过小 ({file_size} bytes)，可能是空文件或损坏"
    
    file_size_mb = file_size / (1024 * 1024)
    if file_size_mb < 0.5:
        print(f"[PCD] ⚠️ 文件较小 ({file_size_mb:.2f} MB)，可能不包含完整的地图数据")
        return True, None
    elif file_size_mb > 100:
        print(f"[PCD] ℹ️ 文件较大 ({file_size_mb:.1f} MB)，ICP 配准可能较慢")
    
    return True, None

def list_available_pcds():
    """列出所有可用的 PCD 文件"""
    pcd_files = {}
    if os.path.exists(PCD_DIR):
        for filename in os.listdir(PCD_DIR):
            if filename.endswith('.pcd'):
                filepath = os.path.join(PCD_DIR, filename)
                size_mb = os.path.getsize(filepath) / (1024 * 1024)
                mtime = os.path.getmtime(filepath)
                import datetime
                mtime_str = datetime.datetime.fromtimestamp(mtime).strftime('%Y-%m-%d %H:%M')
                pcd_files[filename] = {
                    'path': filepath,
                    'size_mb': round(size_mb, 2),
                    'modified': mtime_str
                }
    return pcd_files

# 启动时立即加载所有地图原点
_load_map_origins_from_yaml()
_load_selected_map_state()
_start_tour_monitor()

# 启动时打印可用 PCD 文件信息
print("\n" + "="*60)
print("[PCD] 📋 可用的 PCD 点云地图文件:")
print("="*60)
available_pcds = list_available_pcds()
if available_pcds:
    for name, info in sorted(available_pcds.items()):
        marker = "🔹" if name != "map.pcd" else "📍"
        print(f"  {marker} {name:<20} {info['size_mb']:>6.2f} MB   修改时间: {info['modified']}")
else:
    print("  ⚠️  未找到任何 PCD 文件！")
    print(f"     请确保目录存在并已保存地图: {PCD_DIR}")
print("="*60 + "\n")

# 运动控制（摇杆/FSM）相关全局变量
loco_client = None
current_vx = 0.0
current_vy = 0.0
current_vw = 0.0
odom_lock = threading.Lock()
current_gear = 1

GEAR_SPEEDS = {
    1: {"vx": 0.3, "vy": 0.2, "wz": 0.4},
    2: {"vx": 0.6, "vy": 0.3, "wz": 0.8},
    3: {"vx": 1.0, "vy": 0.5, "wz": 1.2},
}

FSM_MODES = {
    0:   {"name": "ZeroTorque",  "desc": "零力矩",     "group": "基础"},
    1:   {"name": "Damp",        "desc": "阻尼模式",   "group": "基础"},
    3:   {"name": "Sit",         "desc": "坐下",       "group": "姿态"},
    4:   {"name": "Ready",       "desc": "预备模式",   "group": "姿态"},
    200: {"name": "Start",       "desc": "启动运动",   "group": "运动"},
    501: {"name": "Walk",        "desc": "常规走路",   "group": "运动"},
    702: {"name": "Lie2StandUp", "desc": "躺→站",     "group": "姿态"},
    706: {"name": "Squat2Stand", "desc": "蹲↔站",     "group": "姿态"},
    802: {"name": "Run",         "desc": "走跑模式",   "group": "运动"},
    503: {"name": "Dance",       "desc": "舞蹈模式",   "group": "运动"},
}

# ============ 虚拟遥控器模块全局变量 ============
class RemoteState:
    """管理虚拟遥控器的摇杆和按键状态"""
    KEY_MAP = {
        'R1': 0, 'L1': 1, 'Start': 2, 'Select': 3,
        'R2': 4, 'L2': 5, 'F1': 6, 'F3': 7,
        'A': 8, 'B': 9, 'X': 10, 'Y': 11,
        'Up': 12, 'Right': 13, 'Down': 14, 'Left': 15,
    }

    def __init__(self):
        self.lx = 0.0
        self.ly = 0.0
        self.rx = 0.0
        self.ry = 0.0
        self.keys = 0
        self.lock = threading.Lock()

    def set_joystick(self, stick, x, y):
        with self.lock:
            if stick == 'left':
                self.lx = max(-1.0, min(1.0, x))
                self.ly = max(-1.0, min(1.0, y))
            elif stick == 'right':
                self.rx = max(-1.0, min(1.0, x))
                self.ry = max(-1.0, min(1.0, y))

    def set_button(self, name, pressed):
        with self.lock:
            bit = self.KEY_MAP.get(name)
            if bit is not None:
                if pressed:
                    self.keys |= (1 << bit)
                else:
                    self.keys &= ~(1 << bit)

    def get_state(self):
        with self.lock:
            return self.lx, self.ly, self.rx, self.ry, self.keys

    def reset(self):
        with self.lock:
            self.lx = 0.0; self.ly = 0.0
            self.rx = 0.0; self.ry = 0.0
            self.keys = 0


class VirtualRemotePublisher:
    """向 rt/wirelesscontroller 发布 WirelessController_ 消息（完全独立，不依赖init_clients）"""

    def __init__(self):
        self.publisher = None
        self.initialized = False
        self.running = False
        self.publish_thread = None
        self.state = RemoteState()
        self.publish_rate = 100  # Hz

    def init_dds(self, network_interface='eth0'):
        """独立初始化DDS通道和Publisher（与参考项目一致）"""
        global _dds_channel_initialized
        try:
            with _dds_init_lock:
                if not _dds_channel_initialized:
                    ChannelFactoryInitialize(0, network_interface)
                    _dds_channel_initialized = True
            self.publisher = ChannelPublisher("rt/wirelesscontroller", WirelessController_)
            self.publisher.Init()
            self.initialized = True
            self.start_publishing()
            print(f"✅ 虚拟遥控器初始化成功 (接口: {network_interface})，已启动发布线程")
            return True, f"虚拟遥控器初始化成功 (接口: {network_interface})"
        except Exception as e:
            print(f"❌ 虚拟遥控器初始化失败: {e}")
            return False, str(e)

    def start_publishing(self):
        if not self.initialized:
            return False
        if self.running:
            return True
        self.running = True
        self.publish_thread = threading.Thread(target=self._publish_loop, daemon=True)
        self.publish_thread.start()
        return True

    def stop_publishing(self):
        self.running = False
        if self.publish_thread:
            self.publish_thread.join(timeout=2.0)
            self.publish_thread = None

    def _publish_loop(self):
        interval = 1.0 / self.publish_rate
        while self.running:
            try:
                lx, ly, rx, ry, keys = self.state.get_state()
                msg = WirelessController_(lx=lx, ly=ly, rx=rx, ry=ry, keys=keys)
                self.publisher.Write(msg)
            except Exception as e:
                print(f"[VirtualRemote] 发布错误: {e}")
            time.sleep(interval)

    def get_status(self):
        return {'initialized': self.initialized, 'running': self.running}


virtual_remote_publisher = VirtualRemotePublisher()
virtual_remote_connected_clients = 0


# ============ 键盘控制模块 ============

ARM_ACTIONS = [
    {"id": 0,  "key": "0", "name": "release arm",    "map": "release arm",    "need_release": False, "desc": "释放手臂"},
    {"id": 1,  "key": "1", "name": "shake hand",     "map": "shake hand",     "need_release": True,  "desc": "握手"},
    {"id": 2,  "key": "2", "name": "high five",      "map": "high five",      "need_release": True,  "desc": "举手你好"},
    {"id": 3,  "key": "3", "name": "hug",            "map": "hug",            "need_release": True,  "desc": "拥抱"},
    {"id": 4,  "key": "4", "name": "high wave",      "map": "high wave",      "need_release": False, "desc": "拜拜挥手"},
    {"id": 5,  "key": "5", "name": "clap",           "map": "clap",           "need_release": False, "desc": "鼓掌"},
    {"id": 6,  "key": "6", "name": "face wave",      "map": "face wave",      "need_release": False, "desc": "低位挥手"},
    {"id": 7,  "key": "7", "name": "left kiss",      "map": "left kiss",      "need_release": False, "desc": "左飞吻"},
    {"id": 8,  "key": "8", "name": "heart",          "map": "heart",          "need_release": True,  "desc": "比心"},
    {"id": 9,  "key": "9", "name": "right heart",    "map": "right heart",    "need_release": True,  "desc": "右比心"},
    {"id": 10, "key": "z", "name": "hands up",       "map": "hands up",       "need_release": True,  "desc": "双手举起"},
    {"id": 11, "key": "x", "name": "x-ray",          "map": "x-ray",          "need_release": True,  "desc": "迪迦光线"},
    {"id": 12, "key": "c", "name": "right hand up",  "map": "right hand up",  "need_release": True,  "desc": "右手举起"},
    {"id": 13, "key": "v", "name": "reject",         "map": "reject",         "need_release": True,  "desc": "拒绝"},
    {"id": 14, "key": "b", "name": "right kiss",     "map": "right kiss",     "need_release": False, "desc": "右飞吻"},
    {"id": 15, "key": "n", "name": "two-hand kiss",  "map": "two-hand kiss",  "need_release": False, "desc": "双手飞吻"},
]

KEY_TO_ARM_ACTION = {}
for a in ARM_ACTIONS:
    KEY_TO_ARM_ACTION[a["key"]] = a

# 键盘控制专用常量（避免与全局 FSM_MODES 冲突）
KB_FSM_MODES = {
    "0": {"id": 0,   "desc": "零力矩",   "name": "ZeroTorque"},
    "1": {"id": 1,   "desc": "阻尼模式", "name": "Damp"},
    "3": {"id": 3,   "desc": "坐下",     "name": "Sit"},
    "4": {"id": 4,   "desc": "预备模式", "name": "Ready"},
    "5": {"id": 501, "desc": "常规走路", "name": "Walk"},
    "6": {"id": 200, "desc": "启动运动", "name": "Start"},
    "7": {"id": 702, "desc": "躺→站",   "name": "Lie2StandUp"},
    "8": {"id": 706, "desc": "蹲↔站",   "name": "Squat2Stand"},
    "9": {"id": 802, "desc": "走跑模式", "name": "Run"},
}

KB_GEAR_SPEEDS = {
    1: {"vx": 0.3, "vy": 0.2, "wz": 0.4},
    2: {"vx": 0.6, "vy": 0.3, "wz": 0.8},
    3: {"vx": 1.0, "vy": 0.5, "wz": 1.2},
}


class KeyboardController:
    """键盘控制器 - 后台线程持续发送运动指令"""

    def __init__(self):
        self.enabled = False
        self.running = False
        self.control_thread = None
        self.lock = threading.Lock()
        self.consecutive_errors = 0  # 连续错误计数

        # 运动目标值
        self.target_vx = 0.0
        self.target_vy = 0.0
        self.target_wz = 0.0

        # 平滑后的发送值
        self.send_vx = 0.0
        self.send_vy = 0.0
        self.send_wz = 0.0

        # 档位和参数
        self.current_gear = 1
        self.smoothing = 0.15
        self.stop_threshold = 0.005

        # 模式切换 (arm / fsm)
        self.key_mode = "arm"

        # 机械臂状态
        self.arm_executing = False
        self.arm_lock = threading.Lock()

    def enable(self):
        """启用键盘控制"""
        if self.enabled:
            return True, "已启用"
        if not initialized or loco_client is None:
            return False, "SDK未初始化，请先初始化"
        self.enabled = True
        if not self.running:
            self._start_thread()
        print("[Keyboard] ✅ 键盘控制已启用")
        return True, "键盘控制已启用"

    def disable(self):
        """禁用键盘控制"""
        self.enabled = False
        with self.lock:
            self.target_vx = 0.0
            self.target_vy = 0.0
            self.target_wz = 0.0
        try:
            loco_client.StopMove()
        except:
            pass
        print("[Keyboard] ⏹️ 键盘控制已禁用")
        return True, "键盘控制已禁用"

    def _start_thread(self):
        if self.running:
            return
        self.running = True
        self.control_thread = threading.Thread(target=self._control_loop, daemon=True)
        self.control_thread.start()
        print("[Keyboard] 控制线程已启动")

    def _stop_thread(self):
        self.running = False
        if self.control_thread:
            self.control_thread.join(timeout=2.0)
            self.control_thread = None

    def _control_loop(self):
        """后台循环：平滑插值 + 发送运动指令 (50Hz)"""
        while self.running:
            if not self.enabled:
                time.sleep(0.02)
                continue

            # 连续错误过多时降低频率，避免频繁崩溃
            if self.consecutive_errors > 10:
                time.sleep(0.5)
                self.consecutive_errors = 0
                continue

            try:
                global loco_client
                if loco_client is None:
                    time.sleep(0.1)
                    continue

                with self.lock:
                    tvx, tvy, twz = self.target_vx, self.target_vy, self.target_wz

                # 平滑插值
                self.send_vx = self._smooth(self.send_vx, tvx)
                self.send_vy = self._smooth(self.send_vy, tvy)
                self.send_wz = self._smooth(self.send_wz, twz)

                # 发送运动指令
                if (abs(self.send_vx) < self.stop_threshold and
                    abs(self.send_vy) < self.stop_threshold and
                    abs(self.send_wz) < self.stop_threshold):
                    loco_client.StopMove()
                else:
                    loco_client.Move(self.send_vx, self.send_vy, self.send_wz)

                self.consecutive_errors = 0  # 成功后重置错误计数

            except Exception as e:
                self.consecutive_errors += 1
                if self.consecutive_errors <= 3:  # 只打印前几次
                    print(f"[Keyboard] 控制循环异常 ({self.consecutive_errors}次): {e}")
            except SystemExit:
                raise
            except BaseException as e:
                # 捕获所有异常包括可能的底层崩溃信号
                self.consecutive_errors += 1
                print(f"[Keyboard] 底层异常 ({self.consecutive_errors}次): {type(e).__name__}")
                time.sleep(0.5)  # 等待恢复

            time.sleep(0.02)

    def _smooth(self, current, target):
        if abs(target - current) < self.stop_threshold:
            return target
        return current + (target - current) * self.smoothing

    def process_key(self, key):
        """处理按键事件"""
        if not self.enabled:
            return None, "键盘控制未启用"

        key_lower = key.lower()

        # F键：切换 Arm/FSM 模式
        if key_lower == 'f':
            if self.key_mode == "arm":
                self.key_mode = "fsm"
                mode_info = "FSM模式 (数字键切换运动状态)"
            else:
                self.key_mode = "arm"
                mode_info = "Arm模式 (数字键执行手臂动作)"
            return {'type': 'mode_change', 'mode': self.key_mode, 'info': mode_info}, f"切换到{mode_info}"

        # FSM模式下数字键 → 切换运动状态
        if self.key_mode == "fsm" and key_lower in KB_FSM_MODES:
            return self._set_fsm(key_lower)

        # Arm模式下按键 → 执行手臂动作
        if self.key_mode == "arm":
            action_info = KEY_TO_ARM_ACTION.get(key_lower)
            if action_info:
                return self._execute_arm_action(action_info)

        # 运动控制（所有模式通用）
        gear = KB_GEAR_SPEEDS[self.current_gear]
        info = None

        if key in ('w', 'W'):
            self.target_vx = gear["vx"]
            info = f"前进 ({gear['vx']}m/s)"
        elif key in ('s', 'S'):
            self.target_vx = -gear["vx"]
            info = f"后退 ({-gear['vx']}m/s)"
        elif key in ('a', 'A'):
            self.target_vy = gear["vy"]
            info = f"左移 ({gear['vy']}m/s)"
        elif key in ('d', 'D'):
            self.target_vy = -gear["vy"]
            info = f"右移 ({-gear['vy']}m/s)"
        elif key in ('q', 'Q'):
            self.target_wz = gear["wz"]
            info = f"左转 ({gear['wz']}rad/s)"
        elif key in ('e', 'E'):
            self.target_wz = -gear["wz"]
            info = f"右转 ({-gear['wz']}rad/s)"
        elif key == ' ':
            with self.lock:
                self.target_vx = 0.0
                self.target_vy = 0.0
                self.target_wz = 0.0
            try:
                loco_client.StopMove()
            except:
                pass
            info = "急停!"
        elif key == ',':
            if self.current_gear > 1:
                self.current_gear -= 1
                gear_names = {1: "低速", 2: "中速", 3: "高速"}
                info = f"档位↓ {self.current_gear}({gear_names[self.current_gear]})"
        elif key == '.':
            if self.current_gear < 3:
                self.current_gear += 1
                gear_names = {1: "低速", 2: "中速", 3: "高速"}
                info = f"档位↑ {self.current_gear}({gear_names[self.current_gear]})"
        elif key in ('r', 'R'):
            with self.lock:
                self.target_vx = 0.0
                self.target_vy = 0.0
                self.target_wz = 0.0
            info = "速度归零"
        elif key_lower == 't':
            # T键：舞蹈模式 (ID=503)
            return self._set_fsm_direct(503, "舞蹈模式")

        if info:
            return {'type': 'move', 'target': [self.target_vx, self.target_vy, self.target_wz],
                    'gear': self.current_gear}, info
        return None, None

    def release_key(self, key):
        """松开按键时衰减目标速度"""
        if not self.enabled:
            return
        key_lower = key.lower()
        gear = KB_GEAR_SPEEDS[self.current_gear]
        changed = False
        with self.lock:
            if key_lower in ('w', 's') and self.target_vx != 0:
                self.target_vx *= 0.5
                if abs(self.target_vx) < 0.05:
                    self.target_vx = 0.0
                changed = True
            elif key_lower in ('a', 'd') and self.target_vy != 0:
                self.target_vy *= 0.5
                if abs(self.target_vy) < 0.05:
                    self.target_vy = 0.0
                changed = True
            elif key_lower in ('q', 'e') and self.target_wz != 0:
                self.target_wz *= 0.5
                if abs(self.target_wz) < 0.05:
                    self.target_wz = 0.0
                changed = True
        if changed:
            socketio.emit('keyboard_status', self.get_status())

    def _execute_arm_action(self, action_info):
        """执行机械臂动作"""
        global arm_client
        if arm_client is None:
            return {'type': 'error', 'message': '机械臂未初始化'}, "机械臂未初始化"

        with self.arm_lock:
            if self.arm_executing:
                return {'type': 'busy'}, "⏳ 机械臂正在执行中..."
            self.arm_executing = True

        def _run():
            try:
                arm_client.ExecuteAction(action_map.get(action_info["map"]))
                if action_info["need_release"]:
                    time.sleep(2.0)
                    arm_client.ExecuteAction(action_map.get("release arm"))
                socketio.emit('keyboard_status', self.get_status())
            except Exception as e:
                pass
            finally:
                with self.arm_lock:
                    self.arm_executing = False

        t = threading.Thread(target=_run, daemon=True)
        t.start()
        return {'type': 'arm_action', 'action': action_info["desc"]}, f"🤖 执行: {action_info['desc']}"

    def _set_fsm(self, key):
        """设置FSM模式"""
        mode = KB_FSM_MODES[key]
        return self._set_fsm_direct(mode["id"], mode["desc"])

    def _set_fsm_direct(self, fsm_id, desc):
        """直接设置FSM ID"""
        try:
            code = loco_client.SetFsmId(fsm_id)
            if code == 0:
                return {'type': 'fsm', 'fsm_id': fsm_id, 'desc': desc}, f"🔄 FSM → {fsm_id} ({desc}) ✅"
            else:
                return {'type': 'error', 'message': f'FSM切换失败(code:{code})'}, f"❌ FSM失败({code})"
        except Exception as e:
            return {'type': 'error', 'message': str(e)}, f"❌ FSM错误: {e}"

    def get_status(self):
        """获取当前状态"""
        gear_names = {1: "低速", 2: "中速", 3: "高速"}
        return {
            'enabled': self.enabled,
            'running': self.running,
            'mode': self.key_mode,
            'gear': self.current_gear,
            'gear_name': gear_names.get(self.current_gear, "?"),
            'target': [round(self.target_vx, 3), round(self.target_vy, 3), round(self.target_wz, 3)],
            'send': [round(self.send_vx, 3), round(self.send_vy, 3), round(self.send_wz, 3)],
            'arm_executing': self.arm_executing,
        }


# 全局键盘控制器实例
keyboard_controller = KeyboardController()


# 动作列表
action_list = [
    {"id": 0, "name": "release arm", "description": "释放机械臂"},
    {"id": 1, "name": "shake hand", "description": "握手"},
    {"id": 2, "name": "high five", "description": "手举高，你好"},
    {"id": 3, "name": "hug", "description": "拥抱"},
    {"id": 4, "name": "high wave", "description": "挥手"},
    {"id": 5, "name": "clap", "description": "鼓掌"},
    {"id": 6, "name": "face wave", "description": "面部挥手"},
    {"id": 7, "name": "left kiss", "description": "左边亲吻"},
    {"id": 8, "name": "heart", "description": "比心"},
    {"id": 9, "name": "right heart", "description": "右边比心"},
    {"id": 10, "name": "hands up", "description": "双手举起"},
    {"id": 11, "name": "x-ray", "description": "X光"},
    {"id": 12, "name": "right hand up", "description": "右手举起"},
    {"id": 13, "name": "reject", "description": "拒绝"},
    {"id": 14, "name": "right kiss", "description": "右边亲吻"},
    {"id": 15, "name": "two-hand kiss", "description": "双手亲吻"},
]

def _dds_odom_callback(msg: SportModeState_):
    global current_vx, current_vy, current_vw
    with odom_lock:
        current_vx = msg.velocity[0]
        current_vy = msg.velocity[1]
        current_vw = msg.yaw_speed

# DDS通道是否已初始化（ChannelFactoryInitialize只能调用一次）
_dds_channel_initialized = False
# 防止 SocketIO 虚拟遥控器初始化与主 SDK 初始化线程并发调用 ChannelFactoryInitialize
# （并发初始化曾导致 web_arm_control SEGV/ILL 崩溃）
_dds_init_lock = threading.Lock()

# BMS_SOC_PATCH —— 电量（BmsState.soc），/api/status 返回 battery
# DDS 订阅对象必须被全局持有，否则被 GC 后 DDS 回调线程踩空导致 SEGV。
# _dds_subs 保存所有创建过的订阅对象，避免任何局部变量被回收。
_bms_sub = None
_odom_sub = None
_dds_subs = []
bms_soc = None
bms_voltage = None
bms_temperature = None


def _dds_bms_callback(msg):
    global bms_soc, bms_voltage, bms_temperature
    try:
        bms_soc = int(msg.soc)
        packs = list(getattr(msg, "bmsvoltage", []) or [])
        if packs:
            bms_voltage = round(sum(int(v) for v in packs) / 1000.0, 2)
        temps = list(getattr(msg, "temperature", []) or [])
        if temps:
            bms_temperature = int(temps[0])
    except Exception as e:
        print(f"⚠️  BMS 数据解析失败: {e}")


def init_clients(network_interface):
    """初始化机械臂客户端和运动控制客户端"""
    global arm_client, loco_client, initialized, _dds_channel_initialized
    global _bms_sub, _odom_sub
    
    if initialized:
        return True
    
    try:
        with _dds_init_lock:
            if not _dds_channel_initialized:
                ChannelFactoryInitialize(0, network_interface)
                _dds_channel_initialized = True

        loco_client = LocoClient()
        loco_client.SetTimeout(10.0)
        loco_client.Init()
        print(f"✅ 运动控制客户端初始化成功")

        arm_client = G1ArmActionClient()
        arm_client.SetTimeout(10.0)
        try:
            arm_client.Init()
            print(f"✅ 机械臂客户端初始化成功")
        except Exception as e:
            print(f"⚠️  机械臂客户端初始化失败: {e}")
            arm_client = None

        # 初始化语音动作控制器
        voice_action_controller.init_audio(network_interface)
        voice_action_controller.set_arm_client(arm_client)

        # 订阅对象必须被模块级变量强引用；重试时复用，避免旧对象被回收。
        if _odom_sub is None:
            _odom_sub = ChannelSubscriber("rt/odommodestate", SportModeState_)
            _odom_sub.Init(_dds_odom_callback)
            _dds_subs.append(_odom_sub)

        if _bms_sub is None:
            for _bms_topic in ("rt/lf/bmsstate", "rt/bmsstate", "lf/bmsstate"):
                try:
                    sub = ChannelSubscriber(_bms_topic, BmsState_)
                    sub.Init(_dds_bms_callback)
                    _bms_sub = sub
                    _dds_subs.append(sub)
                    print(f"✅ BMS 订阅成功: {_bms_topic}")
                    break
                except Exception as _e:
                    print(f"⚠️  BMS 订阅失败 {_bms_topic}: {_e}")

        initialized = True
        print(f"✅ SDK客户端初始化成功 (网络接口: {network_interface})")

        return True
    except Exception as e:
        print(f"❌ SDK客户端初始化失败: {e}")
        return False

# ===== DANCE_API_PATCH：自训练舞蹈策略接口（只读复用 g1_ctrl 的 DDS 通道） =====
_dance_lock = threading.Lock()
_dance_pub = None
_dance_sub = None  # 必须全局持有订阅对象，否则被 GC 后回调踩空导致 SEGV
_dance_events = []
_dance_cfg = None
DANCE_CFG_PATH = '/home/unitree/huang/g1_mcp/dances.json'
DANCE_FSM_RUN = 802
DANCE_BLOCKED_FSM = {503, 1000, 1, 0}


def _dance_init():
    """懒初始化发布器/事件订阅器（DDS 通道由 app.py 的 init_clients 初始化）。"""
    global _dance_pub, _dance_cfg, _dance_sub
    if _dance_pub is not None:
        return
    if not os.path.exists(DANCE_CFG_PATH):
        raise RuntimeError('舞蹈清单不存在: ' + DANCE_CFG_PATH)
    with open(DANCE_CFG_PATH, encoding='utf-8') as f:
        _dance_cfg = json.load(f)
    _dance_pub = ChannelPublisher('rt/g1mcp/cmd', String_)
    _dance_pub.Init()
    _dance_sub = ChannelSubscriber('rt/g1joystick/event', String_)
    _dance_sub.Init(_dance_on_event)


def _dance_on_event(msg):
    text = getattr(msg, 'data', '') or ''
    with _dance_lock:
        _dance_events.append((time.time(), text))
        if len(_dance_events) > 50:
            del _dance_events[:len(_dance_events) - 50]


def _dance_wait_event(expected, timeout=2.5):
    t0 = time.time()
    while time.time() - t0 < timeout:
        with _dance_lock:
            for ts, text in _dance_events:
                if text == expected and time.time() - ts < 20:
                    return True
        time.sleep(0.05)
    return False


def _dance_fsm():
    """读取当前 FSM（7001 = GetFsmId），失败返回 None。"""
    try:
        if not initialized or loco_client is None:
            return None
        code, data = loco_client._Call(7001, '{}')
        if code == 0 and data:
            v = json.loads(data).get('data')
            return int(v) if isinstance(v, int) else None
    except Exception as e:
        print('[Dance] get fsm failed:', e)
    return None


def _dance_resolve(name):
    if not name:
        return None
    cfg = _dance_cfg or {}
    dances = cfg.get('dances', {})
    key = str(name).strip()
    if key in dances:
        return key
    alias = cfg.get('aliases', {})
    if key.lower() in alias:
        return alias[key.lower()]
    for k, v in dances.items():
        if key == v.get('name') or key == v.get('note'):
            return k
    return None


@app.route('/api/dance/list', methods=['GET'])
def api_dance_list():
    try:
        _dance_init()
        cfg = _dance_cfg or {}
        items = []
        for key, info in (cfg.get('dances') or {}).items():
            items.append({
                'key': key,
                'name': info.get('name', key),
                'duration': info.get('duration', '?'),
                'bgm': info.get('bgm', '-'),
            })
        return jsonify({'ok': True, 'dances': items,
                        'safety': cfg.get('safety', {})})
    except Exception as e:
        return jsonify({'ok': False, 'message': str(e)}), 500


@app.route('/api/dance/play', methods=['POST'])
def api_dance_play():
    try:
        _dance_init()
    except Exception as e:
        return jsonify({'ok': False, 'message': str(e)}), 500
    data = request.get_json() or {}
    key = _dance_resolve(data.get('dance', ''))
    if not key:
        return jsonify({'ok': False, 'message': '未知舞蹈'}), 400
    if subprocess.run(['pgrep', '-f', 'g1_ctrl'], capture_output=True).returncode != 0:
        return jsonify({'ok': False, 'message': 'g1_ctrl 未运行，无法播放舞蹈'}), 500
    with _dance_lock:
        fsm = _dance_fsm()
        if fsm in DANCE_BLOCKED_FSM:
            return jsonify({'ok': False, 'message': '当前状态不能播放舞蹈，请先回到站立/走跑'}), 400
        if fsm is not None and fsm != DANCE_FSM_RUN:
            return jsonify({'ok': False, 'message': '当前 FSM=%s，不能播放舞蹈' % fsm}), 400
        try:
            _dance_pub.Write(String_(data=key))
        except Exception as e:
            return jsonify({'ok': False, 'message': '指令发布失败: ' + str(e)}), 500
    ok = _dance_wait_event('start:' + key, 3.0)
    if not ok:
        return jsonify({'ok': False, 'message': '已发送但未收到启动事件，请检查 g1_ctrl'}), 500
    info = (_dance_cfg or {}).get('dances', {}).get(key, {})
    return jsonify({'ok': True, 'dance': key,
                    'name': info.get('name', key),
                    'duration': info.get('duration', '?'),
                    'message': '已开始播放'})


@app.route('/api/dance/stop', methods=['POST'])
def api_dance_stop():
    try:
        _dance_init()
        _dance_pub.Write(String_(data='stop'))
        return jsonify({'ok': True, 'message': '已发送停止指令'})
    except Exception as e:
        return jsonify({'ok': False, 'message': str(e)}), 500


@app.route('/api/dance/status', methods=['GET'])
def api_dance_status():
    with _dance_lock:
        last = _dance_events[-1][1] if _dance_events else ''
        current = last.split(':', 1)[1] if last.startswith(('start:', 'stop:')) else None
        if last.startswith('stop:'):
            current = None
    return jsonify({'ok': True, 'current': current, 'fsm': _dance_fsm()})


@app.route('/')
def index():
    """主页"""
    return render_template('index.html', actions=action_list)

@app.route("/api/health", methods=["GET"])
def api_health():
    """轻量健康探测：不访问 ROS/SDK，秒回，供手机端判断后端是否在线"""
    return jsonify({"ok": True, "service": "g1-web-arm-control", "initialized": bool(initialized), "battery": bms_soc})

@app.route('/api/init', methods=['POST'])
def init_api():
    """初始化API"""
    global initialized
    
    data = request.get_json() or {}
    network_interface = data.get('network_interface', 'eth0')
    
    if initialized:
        return jsonify({'success': True, 'message': '已经初始化', 'initialized': True})
    
    success = init_clients(network_interface)
    return jsonify({
        'success': success,
        'message': '初始化成功' if success else '初始化失败',
        'initialized': success
    })


# ============================================================
#  语音动作输出模块
# ============================================================
VOICE_ACTIONS = {
    0: {"name": "释放手臂", "en_name": "release arm", "desc": "放松机械臂到自然下垂位置"},
    1: {"name": "握手", "en_name": "shake hand", "desc": "伸出右手握手致意"},
    2: {"name": "击掌", "en_name": "high five", "desc": "高举右手准备击掌"},
    3: {"name": "拥抱", "en_name": "hug", "desc": "张开双臂做出拥抱姿势"},
    4: {"name": "挥手", "en_name": "high wave", "desc": "高高挥动手臂打招呼"},
    5: {"name": "鼓掌", "en_name": "clap", "desc": "双手鼓掌表示赞赏"},
    6: {"name": "面部挥手", "en_name": "face wave", "desc": "在面前挥手示意"},
    7: {"name": "左亲吻", "en_name": "left kiss", "desc": "向左侧飞吻"},
    8: {"name": "比心", "en_name": "heart", "desc": "双手比出爱心形状"},
    9: {"name": "右比心", "en_name": "right heart", "desc": "单手比出爱心形状"},
    10: {"name": "举手", "en_name": "hands up", "desc": "双手高举过头顶"},
    11: {"name": "X光", "en_name": "x-ray", "desc": "做出X射线扫描姿势"},
    12: {"name": "右手举起", "en_name": "right hand up", "desc": "右臂向上伸展"},
    13: {"name": "拒绝", "en_name": "reject", "desc": "做出拒绝/否定的手势"},
    14: {"name": "右亲吻", "en_name": "right kiss", "desc": "向右侧飞吻"},
    15: {"name": "双手吻", "en_name": "two-hand kiss", "desc": "双手同时飞吻"}
}

PRESET_VOICES = {
    "greeting": {
        "label": "问候语",
        "voices": [
            "您好，我是G1机器人！",
            "欢迎来到朝野科技！",
            "很高兴见到您！",
            "大家好，我是您的智能助手。",
            "Hello! Nice to meet you!"
        ]
    },
    "introduction": {
        "label": "讲解介绍",
        "voices": [
            "让我为您介绍一下这里...",
            "这是我们的产品展示区。",
            "请跟随我参观。",
            "这里是公司的核心区域。",
            "接下来我将为您详细讲解。"
        ]
    },
    "interaction": {
        "label": "互动交流",
        "voices": [
            "请问有什么可以帮助您的？",
            "请让一让我通过，谢谢！",
            "请注意安全。",
            "您想了解更多信息吗？",
            "好的，我明白了。"
        ]
    },
    "farewell": {
        "label": "告别道别",
        "voices": [
            "再见，期待下次见面！",
            "感谢您的参观！",
            "有需要随时找我！",
            "祝您生活愉快！",
            "Bye bye! See you next time!"
        ]
    },
    "entertainment": {
        "label": "娱乐表演",
        "voices": [
            "看我给大家表演个节目！",
            "准备好了吗？我要开始啦！",
            "是不是很厉害？",
            "哈哈，好玩吧！",
            "再来一次好不好？"
        ]
    }
}


class VoiceActionController:
    """语音动作控制器 - 输入文本+选择动作，让机器人执行动作并播放语音"""

    def __init__(self):
        self.audio_client = None
        self.arm_client = None
        self._ready = False
        self._executing = False

    def init_audio(self, network_interface):
        """初始化音频和机械臂客户端"""
        try:
            from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient
            self.audio_client = AudioClient()
            self.audio_client.Init()
            self.audio_client.SetTimeout(10.0)
            # 唤醒音频硬件
            for i in range(5):
                try:
                    self.audio_client.GetVolume()
                    break
                except Exception:
                    time.sleep(1)
            self.audio_client.SetVolume(100)
            print("[VoiceAction] 音频系统初始化完成")
        except Exception as e:
            print(f"[VoiceAction] 音频系统初始化失败: {e}")

    def set_arm_client(self, client):
        """设置机械臂客户端（复用已有的）"""
        self.arm_client = client
        if client is not None and self.audio_client is not None:
            self._ready = True

    @property
    def ready(self):
        return self._ready and not self._executing

    def speak(self, text):
        """播放语音"""
        if not text or not text.strip():
            return False, "语音内容为空"
        if self.audio_client is None:
            return False, "音频系统未初始化"
        try:
            self.audio_client.TtsMaker(text.strip(), 0)
            estimated_duration = len(text) * 0.195
            time.sleep(max(estimated_duration, 1.0))
            return True, f"语音播放完成 ({estimated_duration:.1f}s)"
        except Exception as e:
            return False, f"语音播放失败: {e}"

    def execute_action(self, action_id):
        """执行单个动作"""
        if action_id not in VOICE_ACTIONS:
            return False, f"无效的动作ID: {action_id}"
        if self.arm_client is None:
            return False, "机械臂未初始化"

        action_info = VOICE_ACTIONS[action_id]
        try:
            self.arm_client.ExecuteAction(action_map.get(action_info["en_name"]))
            time.sleep(2.0)
            return True, f"动作 '{action_info['name']}' 执行完成"
        except Exception as e:
            return False, f"动作执行失败: {e}"

    def perform_interaction(self, text, action_id, auto_reset=True):
        """组合执行：先动作后语音，最后复位"""
        if self._executing:
            return False, "正在执行中，请稍候"
        if not self._ready:
            return False, "系统未就绪"

        self._executing = True
        results = []

        # Step 1: 执行动作
        if action_id is not None and action_id != -1:
            ok, msg = self.execute_action(action_id)
            results.append({"step": "action", "success": ok, "message": msg})
        else:
            results.append({"step": "action", "success": True, "message": "跳过动作"})

        # Step 2: 播放语音
        if text and text.strip():
            ok, msg = self.speak(text)
            results.append({"step": "voice", "success": ok, "message": msg})
        else:
            results.append({"step": "voice", "success": True, "message": "跳过语音"})

        # Step 3: 复位手臂
        if auto_reset and self.arm_client is not None:
            try:
                self.arm_client.ExecuteAction(99)
                time.sleep(3.0)
                results.append({"step": "reset", "success": True, "message": "手臂复位完成"})
            except Exception as e:
                results.append({"step": "reset", "success": False, "message": f"复位失败: {e}"})

        self._executing = False
        return True, results

    def reset_arm(self):
        """复位手臂"""
        if self.arm_client is None:
            return False, "机械臂未初始化"
        try:
            self.arm_client.ExecuteAction(99)
            time.sleep(3.0)
            return True, "手臂已复位"
        except Exception as e:
            return False, f"复位失败: {e}"


# 全局实例
voice_action_controller = VoiceActionController()


@app.route('/api/voice_actions')
def get_voice_actions():
    """获取语音动作模块的动作列表"""
    return jsonify({
        'actions': VOICE_ACTIONS,
        'preset_voices': PRESET_VOICES,
        'ready': voice_action_controller.ready,
        'executing': voice_action_controller._executing
    })



# ===== TELEMETRY_SIGNAL_PATCH：WiFi 信号质量（给 App 遥测用） =====
def _wifi_signal_quality():
    """返回当前 WiFi 信号质量 0-100；读不到返回 None。"""
    try:
        out = subprocess.check_output(['nmcli', '-t', '-f', 'SIGNAL', 'device', 'wifi', 'list', '--rescan', 'no'],
                                      stderr=subprocess.DEVNULL, timeout=2)
        vals = [int(x) for x in out.decode('utf-8', 'replace').split() if x.strip().isdigit()]
        if vals:
            return max(vals)
    except Exception:
        pass
    try:
        out = subprocess.check_output(['iwconfig'], stderr=subprocess.STDOUT, timeout=2)
        import re as _re
        m = _re.search(r'Link Quality=(\d+)/(\d+)', out.decode('utf-8', 'replace'))
        if m:
            return round(int(m.group(1)) * 100 / int(m.group(2)))
    except Exception:
        pass
    return None


@app.route('/api/status')
def get_status():
    """获取状态"""
    with odom_lock:
        vx, vy, vw = current_vx, current_vy, current_vw
    return jsonify({
        'initialized': initialized,
        'current_action': current_action,
        'navigation_running': navigation_running,
        'rviz_streaming': rviz_streaming,
        'loco_running': loco_running,
        'xiaoye_running': xiaoye_running,
        'exhibition_running': exhibition_running,
        'exhibition_mode': exhibition_mode,
        'exhibition_state': (tour_status_cache or {}).get('state') if exhibition_mode == 'runner' else None,
        'exhibition_progress': ({
            'idx': (tour_status_cache or {}).get('idx'),
            'total': (tour_status_cache or {}).get('total'),
            'loop': (tour_status_cache or {}).get('loop'),
            'repeat_count': (tour_status_cache or {}).get('repeat_count'),
            'distance': (tour_status_cache or {}).get('distance'),
            'message': (tour_status_cache or {}).get('message'),
            'alert': (tour_status_cache or {}).get('alert'),
        } if exhibition_mode == 'runner' else None),
        'mapping_running': mapping_running,
        'selected_map': selected_map,
        'current_gear': current_gear,
        'current_velocity': {'vx': round(vx, 3), 'vy': round(vy, 3), 'wz': round(vw, 3)},
        'battery': bms_soc,
        'battery_voltage': bms_voltage,
        'battery_temp': bms_temperature,
        'signal': _wifi_signal_quality(),
        'error_code': None,  # G1 暂无统一错误码字段，保留兼容
        'control_mode': ('MPC · %d 档' % current_gear) if loco_running else ('REST · %d 档' % current_gear),
        'fsm_modes': {str(k): v for k, v in FSM_MODES.items()},
        'gear_speeds': {str(k): v for k, v in GEAR_SPEEDS.items()},
    })

@app.route('/api/network_interfaces')
def get_network_interfaces():
    """获取系统可用的网络接口列表"""
    interfaces = []
    try:
        with open('/proc/net/dev', 'r') as f:
            for line in f:
                if ':' in line:
                    iface = line.split(':')[0].strip()
                    if iface != 'lo':
                        interfaces.append(iface)
    except:
        pass
    return jsonify({'interfaces': interfaces})

@app.route('/api/actions')
def get_actions():
    """获取动作列表"""
    return jsonify(action_list)

@app.route('/api/set_velocity', methods=['POST'])
def set_velocity():
    """设置速度（摇杆/键盘控制）。导览中摇杆一动即接管（scan 风格）。"""
    if not initialized or loco_client is None:
        return jsonify({'success': False, 'message': '运动控制未初始化'}), 400
    data = request.get_json() or {}
    vx = float(data.get('vx', 0.0))
    vy = float(data.get('vy', 0.0))
    wz = float(data.get('wz', 0.0))
    try:
        moving = abs(vx) >= 0.005 or abs(vy) >= 0.005 or abs(wz) >= 0.005
        if exhibition_running and moving:
            # 摇杆接管：停底盘/取消导览，再进入手动控制（scan 风格）。
            # MPC 禁用与取消目标异步派发，保证摇杆响应；MPC 自身还有 0.5s
            # 无指令看门狗，会主动减速并静默，不会与手动控制抢底盘。
            loco_client.StopMove()
            _set_mpc_enabled_async(False)
            if exhibition_mode == 'runner':
                _stop_tour_runner('摇杆接管，导览已停止', fast=True)
            else:
                _stop_legacy_exhibition('摇杆接管，展览已停止')
            # 导览停止后底盘可能停在站立/停止步态；手动接管需恢复常规走路，
            # 否则后续 Move 会被底盘忽略（与建图时的摇杆前提一致）。
            try:
                loco_client.SetFsmId(501)
            except Exception as _fsm_err:
                print(f"[TOUR] takeover SetFsmId(501) failed: {_fsm_err}")
            time.sleep(0.2)
            socketio.emit('exhibition_status', {
                'status': 'stopped',
                'message': '摇杆接管，导览已停止'
            })
            print("[TOUR] joystick takeover, tour stopped")
        if exhibition_running and not moving:
            # 导览中摇杆回中，不要用零速打断 move_base。
            return jsonify({'success': True, 'message': '导览中，摇杆未接管'})
        if not moving:
            loco_client.StopMove()
        else:
            loco_client.Move(vx, vy, wz)
        return jsonify({'success': True, 'message': f'速度: vx={vx:.2f}, vy={vy:.2f}, wz={wz:.2f}'})
    except Exception as e:
        return jsonify({'success': False, 'message': f'速度设置失败: {str(e)}'}), 500

@app.route('/api/emergency_stop', methods=['POST'])
def emergency_stop():
    """急停：先停止导览/禁用 MPC，再取消 move_base 目标、零速与 StopMove。"""
    if not initialized or loco_client is None:
        return jsonify({'success': False, 'message': '运动控制未初始化'}), 400
    try:
        # 急停优先：先直接停底盘，其余兜底全部异步派发，保证亚秒级响应。
        loco_client.StopMove()
        _set_mpc_enabled_async(False)
        if exhibition_running:
            if exhibition_mode == 'runner':
                _stop_tour_runner('急停', fast=True)
            else:
                _stop_legacy_exhibition('急停')
        _cancel_move_base_goal_and_zero_cmd_async()
        loco_client.StopMove()
        socketio.emit('emergency_stopped', {'message': '急停已触发'})
        return jsonify({'success': True, 'message': '急停成功，导览已停止'})
    except Exception as e:
        return jsonify({'success': False, 'message': f'急停失败: {str(e)}'}), 500

@app.route('/api/set_gear', methods=['POST'])
def set_gear():
    """设置档位"""
    global current_gear
    data = request.get_json() or {}
    gear = int(data.get('gear', 1))
    if gear not in GEAR_SPEEDS:
        return jsonify({'success': False, 'message': f'无效档位: {gear}'}), 400
    current_gear = gear
    gear_names = {1: "低速", 2: "中速", 3: "高速"}
    return jsonify({
        'success': True,
        'message': f'档位: {gear} ({gear_names[gear]})',
        'gear': gear,
        'speeds': GEAR_SPEEDS[gear]
    })

@app.route('/api/set_fsm', methods=['POST'])
def set_fsm():
    """切换FSM模式"""
    if not initialized or loco_client is None:
        return jsonify({'success': False, 'message': '运动控制未初始化'}), 400
    data = request.get_json() or {}
    fsm_id = int(data.get('fsm_id', -1))
    if fsm_id not in FSM_MODES:
        return jsonify({'success': False, 'message': f'未知FSM ID: {fsm_id}'}), 400
    info = FSM_MODES[fsm_id]
    try:
        code = loco_client.SetFsmId(fsm_id)
        if code == 0:
            return jsonify({
                'success': True,
                'message': f'切换成功: {info["desc"]} ({info["name"]})',
                'fsm_id': fsm_id,
                'fsm_info': info
            })
        else:
            return jsonify({
                'success': False,
                'message': f'切换失败 (code: {code})',
                'fsm_id': fsm_id
            }), 500
    except Exception as e:
        return jsonify({'success': False, 'message': f'FSM切换失败: {str(e)}'}), 500

@app.route('/api/get_velocity', methods=['GET'])
def get_velocity():
    """获取当前速度"""
    with odom_lock:
        vx, vy, vw = current_vx, current_vy, current_vw
    return jsonify({
        'vx': round(vx, 3),
        'vy': round(vy, 3),
        'wz': round(vw, 3),
        'gear': current_gear
    })

@app.route('/api/start_navigation', methods=['POST'])
def start_navigation():
    """启动导航功能（包含RViz画面 - VNC交互式）"""
    global navigation_running, navigation_process, rviz_streaming, vnc_process, websockify_process, navigation_log_handle
    
    if navigation_running:
        return jsonify({'success': False, 'message': '导航已经在运行中'}), 400

    if mapping_running:
        return jsonify({'success': False, 'message': '请先停止建图功能再启动导航'}), 400

    if not selected_map:
        return jsonify({
            'success': False,
            'message': '请先在建图模块选择一个地图，然后再启动导航'
        }), 400

    try:
        print("=== 开始清理残留进程 ===")
        if exhibition_running:
            _stop_tour_runner('启动导航，导览已停止')
        _set_mpc_enabled(False)
        _cleanup_nav_nodes()
        subprocess.run(['pkill', '-9', '-f', 'websockify'], capture_output=True)
        time.sleep(1)
        
        g1nav_dir = os.path.expanduser('~/tang/WK/G1Nav2D')
        env = os.environ.copy()
        env['ROS_PACKAGE_PATH'] = f"{g1nav_dir}/devel:{env.get('ROS_PACKAGE_PATH', '')}"
        
        kill_vnc = subprocess.run(
            ['vncserver', '-kill', VNC_DISPLAY],
            capture_output=True, text=True, timeout=5
        )
        print(f"VNC kill输出: {kill_vnc.stdout} {kill_vnc.stderr}")
        
        time.sleep(1)
        
        rosparam_del = subprocess.run(
            ['bash', '-c', f'source {g1nav_dir}/devel/setup.bash && rosparam delete / 2>/dev/null; true'],
            env=env, capture_output=True, timeout=5
        )
        time.sleep(2)
        
        for port in [11311, 6080]:
            try:
                import socket
                s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                s.settimeout(0.5)
                result = s.connect_ex(('localhost', port))
                if result == 0:
                    print(f"端口 {port} 仍被占用")
                else:
                    print(f"端口 {port} 已释放")
                s.close()
            except:
                pass
        
        navigation_process = None
        vnc_process = None
        websockify_process = None
        
        print("=== 启动新的VNC服务器 ===")
        vnc_result = subprocess.run(
            ['vncserver', VNC_DISPLAY, '-geometry', '1920x1080', '-depth', '24',
             '-xstartup', '/usr/bin/xterm', '-localhost', 'no'],
            capture_output=True, text=True, timeout=15
        )
        if vnc_result.returncode != 0:
            error_msg = f'VNC启动失败: {vnc_result.stderr}'
            print(error_msg)
            return jsonify({'success': False, 'message': error_msg}), 500
        
        print(f"VNC服务器已启动: {VNC_DISPLAY} (端口 {VNC_PORT})")
        time.sleep(2)
        
        websockify_process = subprocess.Popen(
            ['websockify', '--web', NOVNC_PATH, str(WEBSOCKIFY_PORT), f'localhost:{VNC_PORT}'],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.PIPE
        )
        time.sleep(1.5)
        
        if websockify_process.poll() is not None:
            _, ws_err = websockify_process.communicate()
            error_msg = f'websockify启动失败: {ws_err.decode()}'
            print(error_msg)
            return jsonify({'success': False, 'message': error_msg}), 500
        
        print(f"websockify已启动: 端口 {WEBSOCKIFY_PORT}")
        
        env = os.environ.copy()
        env['DISPLAY'] = VNC_DISPLAY
        g1nav_dir = os.path.expanduser('~/tang/WK/G1Nav2D')
        env['ROS_PACKAGE_PATH'] = f"{g1nav_dir}/devel:{env.get('ROS_PACKAGE_PATH', '')}"

        print("=== 启动导航 roslaunch ===")
        map_yaml_path = f"/home/unitree/tang/map/{selected_map}.yaml"
        print(f"使用地图: {map_yaml_path}")

        # PCD 选择：{map}.pcd 优先，回退 map.pcd / {map}_ground.pcd 优先，回退 ground_map.pcd
        specific_pcd = os.path.join(PCD_DIR, f'{selected_map}.pcd')
        reloc_pcd = specific_pcd if os.path.exists(specific_pcd) else os.path.join(PCD_DIR, 'map.pcd')
        specific_ground = os.path.join(PCD_DIR, f'{selected_map}_ground.pcd')
        ground_pcd = specific_ground if os.path.exists(specific_ground) else os.path.join(PCD_DIR, 'ground_map.pcd')
        print(f"📦 重定位 PCD: {os.path.basename(reloc_pcd)}")
        print(f"📦 地面滤波 PCD (/filtered_cloud): {os.path.basename(ground_pcd)}")

        # 通过 launch 参数传入地图/PCD，不再在运行期改写 launch 源文件。
        launch_cmd = (
            f"source {g1nav_dir}/devel/setup.bash && "
            f"roslaunch fastlio navigation.launch "
            f"map_yaml:={map_yaml_path} pcd_path:={reloc_pcd} "
            f"ground_pcd:={ground_pcd} camera_pipeline:=false"
        )
        try:
            navigation_log_handle = open(NAV_LOG_FILE, 'a', encoding='utf-8')
            navigation_log_handle.write(
                f"\n===== {time.strftime('%Y-%m-%d %H:%M:%S')} start_navigation "
                f"map={selected_map} =====\n"
            )
            navigation_log_handle.flush()
        except Exception as e:
            print(f"⚠️ 打开导航日志失败（继续启动）: {e}")
            navigation_log_handle = None

        navigation_process = subprocess.Popen(
            ['bash', '-c', launch_cmd],
            cwd=g1nav_dir,
            env=env,
            stdout=navigation_log_handle if navigation_log_handle else subprocess.DEVNULL,
            stderr=subprocess.STDOUT,
            start_new_session=True
        )
        
        print("正在启动导航（包含RViz），等待12秒...")
        time.sleep(12)
        
        result = navigation_process.poll()
        if result is not None:
            tail = ''
            try:
                with open(NAV_LOG_FILE, 'r', encoding='utf-8', errors='replace') as f:
                    tail = ''.join(f.readlines()[-30:])
            except Exception:
                pass
            error_msg = f"导航启动失败，返回码: {result}\n日志尾部:\n{tail}"
            print(error_msg)
            _stop_vnc()
            return jsonify({'success': False, 'message': error_msg}), 500
        
        navigation_running = True
        rviz_streaming = True
        scan_ok, scan_info = _check_scan_publishers()
        print(f"[NAV] /scan publishers ok={scan_ok} info={scan_info}")

        # 若运控进程在导航启动前就存在（未注册到 master），此处自动重启，
        # 避免"界面显示运控运行中、实际不走"的僵尸 MPC。
        if loco_running:
            if _ros_node_registered():
                _set_mpc_enabled(True)
                print('[NAV] 运控节点已注册，保持运行')
            else:
                print('[NAV] 检测到僵尸运控进程（未注册），自动重启 MPC')
                _loco_stop()
                ok_loco, msg_loco, _ = _loco_start('eth0')
                print(f'[NAV] MPC 自动重启: {ok_loco} {msg_loco}')

        socketio.emit('nav_health', {
            'scan_ok': scan_ok,
            'scan_info': scan_info,
            'message': '/scan 避障数据源正常' if scan_ok else '/scan 暂无发布者，避障可能不可用'
        })
        
        socketio.emit('navigation_status', {
            'status': 'started',
            'message': '导航功能已启动'
        })
        socketio.emit('rviz_status', {
            'status': 'started',
            'message': 'RViz画面已启动（可交互）'
        })
        
        msg = '导航功能启动成功，RViz画面已就绪（可交互）'
        if not scan_ok:
            msg += '；⚠️ /scan 暂无发布者，请检查避障链路'
        return jsonify({'success': True, 'message': msg, 'scan_ok': scan_ok})
        
    except Exception as e:
        _stop_vnc()
        return jsonify({'success': False, 'message': f'启动导航失败：{str(e)}'}), 500

def _stop_vnc():
    """停止VNC和websockify"""
    global vnc_process, websockify_process
    try:
        subprocess.run(['vncserver', '-kill', VNC_DISPLAY], capture_output=True, timeout=5)
    except:
        pass
    subprocess.run(['pkill', '-9', '-f', 'websockify'], capture_output=True)
    if websockify_process:
        try:
            websockify_process.kill()
            websockify_process.wait(timeout=3)
        except:
            pass
        websockify_process = None
    vnc_process = None
    time.sleep(1)

@app.route('/api/stop_navigation', methods=['POST'])
def stop_navigation():
    """停止导航功能：先优雅停止导览/子进程，再精确清理导航节点。"""
    global navigation_running, navigation_process, rviz_streaming, navigation_log_handle
    
    if not navigation_running:
        return jsonify({'success': False, 'message': '导航未运行'}), 400
    
    try:
        if exhibition_running:
            _stop_tour_runner('停止导航，导览已停止')
        _set_mpc_enabled(False)
        _hard_stop_path('stop_navigation')

        if navigation_process:
            _terminate_process_group(navigation_process, timeout=8)
            navigation_process = None

        _cleanup_nav_nodes()
        _stop_vnc()

        if navigation_log_handle:
            try:
                navigation_log_handle.close()
            except Exception:
                pass
            navigation_log_handle = None

        time.sleep(1)
        navigation_running = False
        rviz_streaming = False
        
        socketio.emit('navigation_status', {
            'status': 'stopped',
            'message': '导航功能已停止'
        })
        socketio.emit('rviz_status', {
            'status': 'stopped',
            'message': 'RViz画面已停止'
        })
        
        return jsonify({'success': True, 'message': '导航功能已停止'})
        
    except Exception as e:
        return jsonify({'success': False, 'message': f'停止导航失败：{str(e)}'}), 500

@app.route('/api/start_mapping', methods=['POST'])
def start_mapping():
    """启动建图功能（包含RViz画面 - VNC交互式）"""
    global mapping_running, mapping_process, rviz_streaming, vnc_process, websockify_process

    if mapping_running:
        return jsonify({'success': False, 'message': '建图已经在运行中'}), 400

    if navigation_running:
        return jsonify({'success': False, 'message': '请先停止导航功能再启动建图'}), 400

    try:
        print("=== 开始清理残留进程 ===")
        if exhibition_running:
            _stop_tour_runner('启动建图，导览已停止')
        # 建图使用 Tang 手动摇杆（直接 LocoClient），MPC 必须静默。
        _set_mpc_enabled(False)

        subprocess.run(['pkill', '-9', '-f', 'mapping.launch'], capture_output=True)
        subprocess.run(['pkill', '-9', '-f', 'navigation.launch'], capture_output=True)
        subprocess.run(['pkill', '-9', '-f', 'move_base'], capture_output=True)
        subprocess.run(['pkill', '-9', '-f', 'rviz'], capture_output=True)
        subprocess.run(['pkill', '-9', '-f', 'roslaunch'], capture_output=True)
        subprocess.run(['pkill', '-9', '-f', 'rosmaster'], capture_output=True)
        subprocess.run(['pkill', '-9', '-f', 'roscore'], capture_output=True)
        subprocess.run(['pkill', '-9', '-f', 'rosout'], capture_output=True)
        subprocess.run(['pkill', '-9', '-f', 'tf2_ros.*buffer_server'], capture_output=True)
        subprocess.run(['pkill', '-9', '-f', 'robot_state_publisher'], capture_output=True)
        subprocess.run(['pkill', '-9', '-f', 'websockify'], capture_output=True)

        time.sleep(2)

        g1nav_dir = os.path.expanduser('~/tang/WK/G1Nav2D')
        env = os.environ.copy()
        env['ROS_PACKAGE_PATH'] = f"{g1nav_dir}/devel:{env.get('ROS_PACKAGE_PATH', '')}"

        kill_vnc = subprocess.run(
            ['vncserver', '-kill', VNC_DISPLAY],
            capture_output=True, text=True, timeout=5
        )
        print(f"VNC kill输出: {kill_vnc.stdout} {kill_vnc.stderr}")

        time.sleep(1)

        rosparam_del = subprocess.run(
            ['bash', '-c', f'source {g1nav_dir}/devel/setup.bash && rosparam delete / 2>/dev/null; true'],
            env=env, capture_output=True, timeout=5
        )
        time.sleep(2)

        for port in [11311, 6080]:
            try:
                import socket
                s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                s.settimeout(0.5)
                result = s.connect_ex(('localhost', port))
                if result == 0:
                    print(f"端口 {port} 仍被占用")
                else:
                    print(f"端口 {port} 已释放")
                s.close()
            except:
                pass

        mapping_process = None
        vnc_process = None
        websockify_process = None

        print("=== 启动新的VNC服务器 ===")
        vnc_result = subprocess.run(
            ['vncserver', VNC_DISPLAY, '-geometry', '1920x1080', '-depth', '24',
             '-xstartup', '/usr/bin/xterm', '-localhost', 'no'],
            capture_output=True, text=True, timeout=15
        )
        if vnc_result.returncode != 0:
            error_msg = f'VNC启动失败: {vnc_result.stderr}'
            print(error_msg)
            return jsonify({'success': False, 'message': error_msg}), 500

        print(f"VNC服务器已启动: {VNC_DISPLAY} (端口 {VNC_PORT})")
        time.sleep(2)

        websockify_process = subprocess.Popen(
            ['websockify', '--web', NOVNC_PATH, str(WEBSOCKIFY_PORT), f'localhost:{VNC_PORT}'],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.PIPE
        )
        time.sleep(1.5)

        if websockify_process.poll() is not None:
            _, ws_err = websockify_process.communicate()
            error_msg = f'websockify启动失败: {ws_err.decode()}'
            print(error_msg)
            return jsonify({'success': False, 'message': error_msg}), 500

        print(f"websockify已启动: 端口 {WEBSOCKIFY_PORT}")

        env = os.environ.copy()
        env['DISPLAY'] = VNC_DISPLAY
        g1nav_dir = os.path.expanduser('~/tang/WK/G1Nav2D')
        env['ROS_PACKAGE_PATH'] = f"{g1nav_dir}/devel:{env.get('ROS_PACKAGE_PATH', '')}"

        print("=== 启动建图 roslaunch ===")
        mapping_process = subprocess.Popen(
            ['bash', '-c', f'source {g1nav_dir}/devel/setup.bash && roslaunch fastlio mapping.launch'],
            cwd=g1nav_dir,
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE
        )

        print("正在启动建图（包含RViz），等待12秒...")
        time.sleep(12)

        result = mapping_process.poll()
        if result is not None:
            stdout, stderr = mapping_process.communicate()
            error_msg = f"建图启动失败，返回码: {result}\nSTDERR: {stderr.decode()}"
            print(error_msg)
            _stop_vnc()
            return jsonify({'success': False, 'message': error_msg}), 500

        mapping_running = True
        rviz_streaming = True

        socketio.emit('mapping_status', {
            'status': 'started',
            'message': '建图功能已启动'
        })
        socketio.emit('rviz_status', {
            'status': 'started',
            'message': 'RViz画面已启动（可交互）'
        })

        return jsonify({'success': True, 'message': '建图功能启动成功，RViz画面已就绪（可交互）'})

    except Exception as e:
        _stop_vnc()
        return jsonify({'success': False, 'message': f'启动建图失败：{str(e)}'}), 500

@app.route('/api/stop_mapping', methods=['POST'])
def stop_mapping():
    """停止建图功能"""
    global mapping_running, mapping_process, rviz_streaming

    if not mapping_running:
        return jsonify({'success': False, 'message': '建图未运行'}), 400

    try:
        subprocess.run(['pkill', '-9', '-f', 'mapping.launch'], capture_output=True)
        subprocess.run(['pkill', '-9', '-f', 'navigation.launch'], capture_output=True)
        subprocess.run(['pkill', '-9', '-f', 'move_base'], capture_output=True)
        subprocess.run(['pkill', '-9', '-f', 'rviz'], capture_output=True)
        subprocess.run(['pkill', '-9', '-f', 'roslaunch'], capture_output=True)
        subprocess.run(['pkill', '-9', '-f', 'roscore'], capture_output=True)
        subprocess.run(['pkill', '-9', '-f', 'rosout'], capture_output=True)
        subprocess.run(['pkill', '-9', '-f', 'rosmaster'], capture_output=True)
        subprocess.run(['pkill', '-9', '-f', 'tf2_ros.*buffer_server'], capture_output=True)
        subprocess.run(['pkill', '-9', '-f', 'robot_state_publisher'], capture_output=True)

        if mapping_process:
            try:
                mapping_process.kill()
                mapping_process.wait(timeout=5)
            except:
                pass
            mapping_process = None

        _stop_vnc()

        # 清理 roslaunch -9 后可能残留的建图子节点（避免孤儿进程占 CPU）。
        for pattern in MAPPING_NODE_PATTERNS:
            subprocess.run(['pkill', '-9', '-f', pattern], capture_output=True)

        time.sleep(2)

        mapping_running = False
        rviz_streaming = False

        socketio.emit('mapping_status', {
            'status': 'stopped',
            'message': '建图功能已停止'
        })
        socketio.emit('rviz_status', {
            'status': 'stopped',
            'message': 'RViz画面已停止'
        })

        return jsonify({'success': True, 'message': '建图功能已停止'})

    except Exception as e:
        return jsonify({'success': False, 'message': f'停止建图失败：{str(e)}'}), 500

@app.route('/api/save_map', methods=['POST'])
def save_map():
    """保存地图（支持自定义名称，自动修正 yaml 中的 nan 为 0，同时保存 3D PCD 点云地图）"""
    if not mapping_running:
        return jsonify({'success': False, 'message': '建图未运行，无法保存地图'}), 400

    try:
        data = request.get_json() or {}
        map_name = data.get('map_name', 'mymap').strip()

        if not map_name:
            return jsonify({'success': False, 'message': '地图名称不能为空'}), 400

        if not map_name.replace('_', '').replace('-', '').isalnum():
            return jsonify({'success': False, 'message': '地图名称只能包含字母、数字、下划线和连字符'}), 400

        g1nav_dir = os.path.expanduser('~/tang/WK/G1Nav2D')
        map_dir = '/home/unitree/tang/map'
        map_path = f"{map_dir}/{map_name}"
        pcd_dir = PCD_DIR
        pcd_path = f"{pcd_dir}/{map_name}.pcd"
        pcd_ground_path = f"{pcd_dir}/{map_name}_ground.pcd"
        pcd_default_path = f"{pcd_dir}/map.pcd"
        pcd_ground_default_path = f"{pcd_dir}/ground_map.pcd"

        env = os.environ.copy()
        env['ROS_PACKAGE_PATH'] = f"{g1nav_dir}/devel:{env.get('ROS_PACKAGE_PATH', '')}"

        print(f"=== 保存地图: {map_path} ===")

        # 步骤 1: 保存 2D 栅格地图（pgm + yaml）
        save_2d_process = subprocess.Popen(
            ['bash', '-c', f'source {g1nav_dir}/devel/setup.bash && rosrun map_server map_saver map:=/projected_map -f {map_path}'],
            cwd=g1nav_dir,
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE
        )
        stdout, stderr = save_2d_process.communicate(timeout=30)

        pcd_save_success = False
        pcd_ground_save_success = False
        pcd_save_message = ""

        if save_2d_process.returncode == 0:
            yaml_file = f"{map_path}.yaml"

            if os.path.exists(yaml_file):
                try:
                    with open(yaml_file, 'r') as f:
                        content = f.read()

                    import re
                    content_modified = re.sub(r'\bnan\b', '0.000000', content)

                    if content_modified != content:
                        with open(yaml_file, 'w') as f:
                            f.write(content_modified)
                        print(f"✅ 已修正 {yaml_file} 中的 nan 为 0")
                except Exception as e:
                    print(f"⚠️  修正 yaml 文件失败: {e}")

            # 步骤 2: 保存 3D PCD 点云地图（用于重定位）
            # 注意：使用 resolution=1.0 作为标志位，通知 C++ 同时保存 ground_map
            # 必须用 YAML flow mapping 语法 {key: val, key: val}，否则 rosservice 解析为单 arg 时会 YAML 报错
            print(f"=== 保存 PCD 点云地图: {pcd_path} ===")
            try:
                pcd_save_process = subprocess.Popen(
                    ['bash', '-c', f'source {g1nav_dir}/devel/setup.bash && rosservice call /save_map "{{save_path: \'{pcd_path}\', resolution: 1.0}}"'],
                    cwd=g1nav_dir,
                    env=env,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE
                )
                pcd_stdout, pcd_stderr = pcd_save_process.communicate(timeout=30)

                if pcd_save_process.returncode == 0:
                    if os.path.exists(pcd_path) and os.path.getsize(pcd_path) > 10240:
                        file_size_mb = os.path.getsize(pcd_path) / (1024 * 1024)
                        print(f"✅ PCD 地图已保存: {pcd_path} ({file_size_mb:.2f} MB)")
                        pcd_save_success = True
                    else:
                        pcd_save_message = "PCD 文件未生成或过小"
                        print(f"⚠️ {pcd_save_message}")
                else:
                    err_text = pcd_stderr.decode(errors='replace')
                    out_text = pcd_stdout.decode(errors='replace')
                    print(f"❌ PCD 保存 returncode={pcd_save_process.returncode}")
                    print(f"   STDOUT: {out_text[:500]}")
                    print(f"   STDERR: {err_text[:1500]}")
                    pcd_save_message = f"PCD 保存失败 (rc={pcd_save_process.returncode}): {err_text[:200]}"
                    print(f"⚠️ {pcd_save_message}")

                # 检查 ground_map 是否也已保存
                if os.path.exists(pcd_ground_path) and os.path.getsize(pcd_ground_path) > 1024:
                    ground_size_mb = os.path.getsize(pcd_ground_path) / (1024 * 1024)
                    print(f"✅ Ground PCD 已保存: {pcd_ground_path} ({ground_size_mb:.2f} MB)")
                    pcd_ground_save_success = True
                else:
                    print(f"ℹ️ Ground PCD 未生成（可能没有地面点云数据）")
            except subprocess.TimeoutExpired:
                pcd_save_message = "PCD 保存超时"
                print(f"⚠️ {pcd_save_message}")
            except Exception as e:
                pcd_save_message = f"PCD 保存异常: {str(e)}"
                print(f"⚠️ {pcd_save_message}")

            # 步骤 3: 同时更新默认 map.pcd / ground_map.pcd（保持向后兼容）
            try:
                if os.path.exists(pcd_path) and pcd_path != pcd_default_path:
                    import shutil
                    shutil.copy2(pcd_path, pcd_default_path)
                    print(f"✅ 已同步更新默认 PCD: {pcd_default_path}")
            except Exception as e:
                print(f"⚠️ 同步默认 PCD 失败: {e}")

            try:
                if os.path.exists(pcd_ground_path) and pcd_ground_path != pcd_ground_default_path:
                    import shutil
                    shutil.copy2(pcd_ground_path, pcd_ground_default_path)
                    print(f"✅ 已同步更新默认 Ground PCD: {pcd_ground_default_path}")
            except Exception as e:
                print(f"⚠️ 同步默认 Ground PCD 失败: {e}")

            # 组合返回消息
            pcd_save_message = ""
            if pcd_save_success:
                pcd_save_message = f"PCD 已保存 ({os.path.getsize(pcd_path) / (1024 * 1024):.2f} MB)"
                if pcd_ground_save_success:
                    pcd_save_message += f" | Ground PCD 已保存 ({os.path.getsize(pcd_ground_path) / (1024 * 1024):.2f} MB)"

            socketio.emit('map_saved', {
                'status': 'success',
                'message': f'地图保存成功：{map_path}',
                'map_name': map_name,
                'pcd_saved': pcd_save_success,
                'pcd_ground_saved': pcd_ground_save_success,
                'pcd_message': pcd_save_message
            })
            return jsonify({
                'success': True,
                'message': f'地图保存成功：{map_path}' + (f' | {pcd_save_message}' if pcd_save_message else ''),
                'map_name': map_name,
                'pcd_saved': pcd_save_success,
                'pcd_ground_saved': pcd_ground_save_success,
                'pcd_path': pcd_path,
                'pcd_ground_path': pcd_ground_path
            })
        else:
            error_msg = f"地图保存失败: {stderr.decode()}"
            print(error_msg)
            return jsonify({'success': False, 'message': error_msg}), 500

    except Exception as e:
        return jsonify({'success': False, 'message': f'保存地图失败：{str(e)}'}), 500

@app.route('/api/get_maps', methods=['GET'])
def get_maps():
    """获取可用地图列表"""
    try:
        map_dir = '/home/unitree/tang/map'

        if not os.path.exists(map_dir):
            return jsonify({
                'success': True,
                'maps': [],
                'message': '地图目录不存在'
            })

        maps = []
        for file in os.listdir(map_dir):
            if file.endswith('.yaml') and not file.endswith('.yaml.old'):
                map_name = file[:-5]
                pgm_file = f"{map_name}.pgm"
                if os.path.exists(os.path.join(map_dir, pgm_file)):
                    file_stat = os.stat(os.path.join(map_dir, file))
                    maps.append({
                        'name': map_name,
                        'path': f"{map_dir}/{map_name}",
                        'modified_time': file_stat.st_mtime
                    })

        maps.sort(key=lambda x: x['modified_time'], reverse=True)

        return jsonify({
            'success': True,
            'maps': maps,
            'selected_map': selected_map
        })

    except Exception as e:
        return jsonify({'success': False, 'message': f'获取地图列表失败：{str(e)}'}), 500

@app.route('/api/select_map', methods=['POST'])
def select_map():
    """选择用于导航的地图"""
    global selected_map

    try:
        data = request.get_json() or {}
        map_name = data.get('map_name', '').strip()

        if not map_name:
            return jsonify({'success': False, 'message': '请选择一个地图'}), 400

        map_dir = '/home/unitree/tang/map'
        yaml_file = f"{map_dir}/{map_name}.yaml"
        pgm_file = f"{map_dir}/{map_name}.pgm"

        if not os.path.exists(yaml_file) or not os.path.exists(pgm_file):
            return jsonify({'success': False, 'message': f'地图文件不存在: {map_name}'}), 400

        selected_map = map_name
        _save_selected_map_state()

        socketio.emit('map_selected', {
            'status': 'success',
            'message': f'已选择地图: {map_name}',
            'map_name': map_name
        })

        return jsonify({
            'success': True,
            'message': f'已选择地图: {map_name}',
            'map_name': map_name
        })

    except Exception as e:
        return jsonify({'success': False, 'message': f'选择地图失败：{str(e)}'}), 500

def _loco_start(network_interface='eth0'):
    """启动 MPC 速度桥节点；返回 (ok, message, logs)。"""
    global loco_running, loco_process, loco_log_thread, loco_log_buffer
    if loco_running and loco_process is not None and loco_process.poll() is None:
        if _ros_node_registered():
            _set_mpc_enabled(True)
            return True, '运动控制已在运行', loco_log_buffer.copy()
        # 进程存活但未注册到 master（多在导航启动前就点了"开启运动控制"）：
        # 这类"僵尸 MPC"不会转发 /cmd_vel，必须重启。
        print('[MPC] 进程存在但未注册到 ROS master，重启 MPC')
        _loco_stop()
    if not navigation_running:
        return False, '请先启动导航功能，再启动运动控制（MPC 需要 ROS master）', loco_log_buffer.copy()
    try:
        subprocess.run(['pkill', '-9', '-f', 'g1_control_mpc'], capture_output=True)
        subprocess.run(['pkill', '-9', '-f', 'python3.9.*g1_control'], capture_output=True)
        time.sleep(0.5)

        env = os.environ.copy()
        env['PYTHONPATH'] = f"{os.path.expanduser('~/tang/WK/unitree_sdk2_python')}:{env.get('PYTHONPATH', '')}"
        env['PYTHONUNBUFFERED'] = '1'

        loco_process = subprocess.Popen(
            ['python3.9', '-u', '/home/unitree/tang/WK/unitree_sdk2_python/example/g1/high_level/g1_control_mpc_stable_fast.py', network_interface],
            cwd=os.path.expanduser('~/tang/WK/unitree_sdk2_python/example/g1/high_level'),
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True
        )
        loco_log_buffer = []
        loco_running = True

        def read_loco_logs():
            global loco_log_buffer, loco_running
            try:
                while loco_running:
                    proc = loco_process
                    if proc is None or proc.poll() is not None:
                        break
                    line = proc.stdout.readline()
                    if line:
                        loco_log_buffer.append(line.strip())
                        if len(loco_log_buffer) > 100:
                            loco_log_buffer.pop(0)
                        socketio.emit('loco_log', {
                            'line': line.strip(),
                            'full_log': loco_log_buffer.copy()
                        })
                    else:
                        time.sleep(0.01)
            except Exception as e:
                print(f"日志读取线程异常: {e}")

        loco_log_thread = threading.Thread(target=read_loco_logs, daemon=True)
        loco_log_thread.start()

        print("正在启动运动控制...")
        time.sleep(3)
        if loco_process.poll() is not None:
            loco_running = False
            log_content = "\n".join(loco_log_buffer) if loco_log_buffer else "无日志"
            error_msg = f"运动控制启动失败，返回码: {loco_process.returncode}\n日志: {log_content}"
            print(error_msg)
            return False, error_msg, loco_log_buffer.copy()

        if not _wait_node_registered(timeout=6.0):
            log_content = "\n".join(loco_log_buffer) if loco_log_buffer else "无日志"
            print(f"[MPC] 未注册到 ROS master，终止。日志: {log_content[:300]}")
            try:
                loco_process.kill()
            except Exception:
                pass
            loco_process = None
            loco_running = False
            return False, ('运动控制节点未能注册到 ROS master。'
                           '请确认导航已启动（rosmaster 可用）后重试。'), loco_log_buffer.copy()

        _set_mpc_enabled(True)
        socketio.emit('loco_status', {'status': 'started', 'message': '运动控制已启动'})
        return True, '运动控制启动成功', loco_log_buffer.copy()
    except Exception as e:
        loco_running = False
        return False, f'启动运动控制失败：{e}', loco_log_buffer.copy()


def _loco_stop():
    """停止 MPC 节点（手动/建图时保证底盘控制权单一）。"""
    global loco_running, loco_process
    try:
        _set_mpc_enabled_async(False)
        subprocess.run(['pkill', '-9', '-f', 'g1_control_mpc'], capture_output=True)
        subprocess.run(['pkill', '-9', '-f', 'python3.9.*g1_control'], capture_output=True)
        if loco_process:
            try:
                loco_process.kill()
            except Exception:
                pass
        loco_process = None
        time.sleep(0.5)
        loco_running = False
        socketio.emit('loco_status', {'status': 'stopped', 'message': '运动控制已停止'})
        return True, '运动控制已停止'
    except Exception as e:
        loco_running = False
        return False, f'停止运动控制失败：{e}'


def _ensure_loco_running(network_interface='eth0'):
    """导览前确保 MPC 已启动、已注册到 master 并使能；返回 (ok, message)。"""
    if loco_running and loco_process is not None and loco_process.poll() is None:
        if _ros_node_registered():
            _set_mpc_enabled(True)
            return True, '运动控制已就绪'
        print('[MPC] 导览前发现僵尸 MPC（未注册），自动重启')
        _loco_stop()
    ok, msg, _logs = _loco_start(network_interface)
    if ok:
        _set_mpc_enabled(True)
    return ok, msg


@app.route('/api/toggle_loco', methods=['POST'])
def toggle_loco():
    """切换运动控制状态"""
    try:
        data = request.get_json(silent=True) or {}
    except Exception:
        data = {}
    network_interface = data.get('network_interface', 'eth0')

    if loco_running:
        ok, msg = _loco_stop()
        return jsonify({'success': ok, 'message': msg}), (200 if ok else 500)

    ok, msg, logs = _loco_start(network_interface)
    if ok:
        return jsonify({'success': True, 'message': msg, 'logs': logs})
    return jsonify({'success': False, 'message': msg, 'logs': logs}), 500

def check_and_kill_xiaoye_processes():
    """检查并杀死所有相关进程"""
    global xiaoye_process
    
    # 先杀死可能存在的相关进程
    subprocess.run(['pkill', '-f', 'main.py.*xiaozhi'], capture_output=True)
    subprocess.run(['pkill', '-f', 'py-xiaozhi'], capture_output=True)
    subprocess.run(['pkill', '-f', 'python3.9.*main.py'], capture_output=True)
    
    # 清理进程对象
    if xiaoye_process:
        try:
            xiaoye_process.kill()
        except:
            pass
        xiaoye_process = None


def _announce_xiaoye_started():
    # XIAOYE_ANNOUNCE_V4 —— 用独立进程播报：进程内 TtsMaker 会与控制线程/
    # py-xiaozhi 并发使用 G1 音频，曾导致 web_arm_control SEGV。
    try:
        _script = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'announce_xiaoye.py')
        subprocess.Popen(
            ['/usr/bin/python3.8', _script],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            start_new_session=True,
        )
        print('[Xiaoye] 已启动播报进程')
    except Exception as e:
        print(f'[Xiaoye] 启动播报失败: {e}')


@app.route('/api/start_xiaoye', methods=['POST'])
def start_xiaoye():
    """启动小野AI"""
    global xiaoye_running, xiaoye_process
    
    if xiaoye_running:
        return jsonify({'success': False, 'message': '小野AI已经在运行中'}), 400

    # 已有 py-xiaozhi 进程（例如 g1-xiaozhi.service 拉起的）就直接复用，
    # 不能再起第二个实例抢 G1 音频/DDS。
    # XIAOYE_REUSE_V3 —— 实际 cmdline 是 `main.py --mode cli ...`，不含目录；
    # 优先看 systemd 单元，其次再按完整参数名 pgrep（排除自身 shell）。
    try:
        _existing = ''
        if subprocess.run(['systemctl', 'is-active', '--quiet', 'g1-xiaozhi']).returncode == 0:
            _existing = 'g1-xiaozhi.service'
        else:
            _out = subprocess.run(
                ['pgrep', '-af', 'main.py --mode cli --protocol websocket'],
                capture_output=True, text=True, timeout=2,
            ).stdout
            _lines = [l for l in _out.splitlines() if 'pgrep' not in l and 'bash -c' not in l]
            _existing = '\n'.join(_lines).strip()
    except Exception:
        _existing = ''
    if _existing:
        xiaoye_running = True
        socketio.emit('xiaoye_status', {
            'status': 'started',
            'message': '小野AI已启动，可使用唤醒词唤醒'
        })
        _announce_xiaoye_started()
        return jsonify({'success': True, 'message': '小野AI已在运行，可直接使用唤醒词'})
    
    try:
        # 启动前先清理可能存在的残留进程
        check_and_kill_xiaoye_processes()
        
        project_dir = '/home/unitree/tang/WK/PythonProject/py-xiaozhi-main'
        log_dir = os.path.join(project_dir, 'logs')
        log_file = os.path.join(log_dir, 'startup.log')
        
        # 创建日志目录
        os.makedirs(log_dir, exist_ok=True)
        
        # 设置环境变量（参考start_g1.sh）
        env = os.environ.copy()
        env['PYTHONPATH'] = f"{project_dir}:{env.get('PYTHONPATH', '')}"
        env['DISPLAY'] = ':0'
        env['XDG_RUNTIME_DIR'] = '/run/user/1000'
        
        # 记录启动日志
        with open(log_file, 'a') as f:
            f.write("========================================\n")
            f.write(f"启动时间: {time.strftime('%Y-%m-%d %H:%M:%S')}\n")
            f.write(f"工作目录: {project_dir}\n")
            f.write(f"Python路径: /usr/bin/python3.9\n")
            f.write("========================================\n")
        
        # 使用绝对路径启动（参考start_g1.sh），输出重定向到日志文件
        log_fd = open(log_file, 'a')
        xiaoye_process = subprocess.Popen(
            ['/usr/bin/python3.9', '/home/unitree/tang/WK/PythonProject/py-xiaozhi-main/main.py', '--mode', 'cli', '--protocol', 'websocket'],
            cwd=project_dir,
            env=env,
            stdout=log_fd,
            stderr=subprocess.STDOUT,
            preexec_fn=os.setsid  # 创建新进程组，便于后续杀死
        )
        
        print("正在启动小野AI...")
        time.sleep(5)  # 等待启动
        
        # 检查是否正常启动
        result = xiaoye_process.poll()
        if result is not None:
            # 读取日志文件获取详细错误信息
            error_msg = f"小野AI启动失败，返回码: {result}\n"
            try:
                with open(log_file, 'r') as f:
                    log_content = f.read()
                    # 获取最后10行日志
                    lines = log_content.split('\n')[-10:]
                    error_msg += "最近日志:\n" + '\n'.join(lines)
            except:
                error_msg += "无法读取日志文件"
            
            print(error_msg)
            # 重置状态
            xiaoye_process = None
            return jsonify({'success': False, 'message': error_msg}), 500
        
        xiaoye_running = True
        socketio.emit('xiaoye_status', {
            'status': 'started',
            'message': '小野AI已启动，可使用唤醒词唤醒'
        })
        # XIAOYE_ANNOUNCE_V2 —— 同步播报，避免后台线程并发使用音频/DDS
        _announce_xiaoye_started()
        return jsonify({'success': True, 'message': '小野AI启动成功，可使用唤醒词唤醒'})
        
    except Exception as e:
        # 发生异常时确保状态正确
        xiaoye_running = False
        xiaoye_process = None
        return jsonify({'success': False, 'message': f'启动小野AI失败：{str(e)}'}), 500


@app.route('/api/stop_xiaoye', methods=['POST'])
def stop_xiaoye():
    """停止小野AI"""
    global xiaoye_running, xiaoye_process
    
    if not xiaoye_running:
        return jsonify({'success': False, 'message': '小野AI未运行'}), 400
    
    try:
        # 强力杀死所有相关进程
        # 使用 -9 参数强制杀死（SIGKILL）
        subprocess.run(['pkill', '-9', '-f', 'main.py'], capture_output=True)
        subprocess.run(['pkill', '-9', '-f', 'py-xiaozhi'], capture_output=True)
        subprocess.run(['pkill', '-9', '-f', 'python3.9.*main'], capture_output=True)
        subprocess.run(['pkill', '-9', '-f', 'python3.*xiaozhi'], capture_output=True)
        
        # 尝试杀死进程组（因为启动时使用了preexec_fn=os.setsid）
        if xiaoye_process:
            try:
                os.killpg(os.getpgid(xiaoye_process.pid), subprocess.signal.SIGKILL)
            except:
                try:
                    os.kill(xiaoye_process.pid, subprocess.signal.SIGKILL)
                except:
                    pass
            xiaoye_process = None
        
        # 等待一下确保进程完全终止
        time.sleep(1)
        
        xiaoye_running = False
        socketio.emit('xiaoye_status', {
            'status': 'stopped',
            'message': '小野AI已停止'
        })
        return jsonify({'success': True, 'message': '小野AI已停止'})
    except Exception as e:
        return jsonify({'success': False, 'message': f'停止小野AI失败：{str(e)}'}), 500


# ============================================================
#  人脸识别模块 (g1_face_greet.py 子进程)
# ============================================================

def _terminate_process_group(proc, timeout=10):
    """优雅停止子进程：先 SIGTERM 整个进程组，轮询等待退出，超时才 SIGKILL。

    避免 SIGKILL 强杀正在流式传输 RealSense 的子进程，导致 uvcvideo 不释放设备
    (后续 pipeline.start() 报 errno=16 Device or resource busy)。
    proc 用 preexec_fn=os.setsid 启动，故有独立进程组，可整组发信号。
    """
    import signal as _signal
    if proc is None or proc.poll() is not None:
        return
    try:
        pgid = os.getpgid(proc.pid)
    except Exception:
        pgid = proc.pid
    # 1. SIGTERM 优雅停止 (子进程的 SIGTERM 处理器会置 running=False → pipeline.stop())
    try:
        os.killpg(pgid, _signal.SIGTERM)
    except Exception:
        try:
            proc.terminate()
        except Exception:
            pass
    # 2. 轮询等待退出
    deadline = time.time() + timeout
    while time.time() < deadline:
        if proc.poll() is not None:
            return
        time.sleep(0.2)
    # 3. 仍存活 → SIGKILL 兜底
    print(f"[kill] 进程 {proc.pid} {timeout}s 未优雅退出，SIGKILL 兜底")
    try:
        os.killpg(pgid, _signal.SIGKILL)
    except Exception:
        try:
            proc.kill()
        except Exception:
            pass
    try:
        proc.wait(timeout=2)
    except Exception:
        pass


def _check_and_kill_face_greet_processes():
    """清理可能残留的人脸识别进程 (SIGTERM 优先，避免相机卡死)"""
    global face_greet_process
    # 1. 优雅停止所有 g1_face_greet.py 实例 (含游离进程)
    subprocess.run(['pkill', '-TERM', '-f', 'g1_face_greet.py'], capture_output=True, timeout=5)
    # 2. 跟踪的进程：SIGTERM → 轮询等待 → 超时 SIGKILL
    if face_greet_process:
        _terminate_process_group(face_greet_process, timeout=10)
        face_greet_process = None
    # 3. 兜底：仍存活的游离进程强杀
    subprocess.run(['pkill', '-9', '-f', 'g1_face_greet.py'], capture_output=True, timeout=5)


@app.route('/api/start_face_greet', methods=['POST'])
def start_face_greet():
    """启动人脸识别模块 (拍照→百度识别→挥手+语音)"""
    global face_greet_running, face_greet_process, face_greet_log_thread, face_greet_log_buffer
    global gesture_control_running  # 需要检查手势识别是否占用相机

    if face_greet_running:
        return jsonify({'success': False, 'message': '人脸识别模块已在运行中'}), 400

    # 手势识别与人脸识别共用 RealSense 相机, 不可同时运行
    if gesture_control_running:
        return jsonify({'success': False, 'message': '手势识别正在运行, 请先停止 (相机占用冲突)'}), 400

    try:
        _check_and_kill_face_greet_processes()
        time.sleep(0.3)

        try:
            data = request.get_json() or {}
        except Exception:
            data = {}
        network_interface = data.get('network_interface', 'eth0')

        env = os.environ.copy()
        env['PYTHONPATH'] = f"{os.path.expanduser('~/tang/WK/unitree_sdk2_python')}:{env.get('PYTHONPATH', '')}"
        env['PYTHONUNBUFFERED'] = '1'

        face_greet_process = subprocess.Popen(
            ['python3.8', '-u', FACE_GREET_SCRIPT, network_interface],
            cwd=os.path.dirname(FACE_GREET_SCRIPT),
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            preexec_fn=os.setsid,
        )

        face_greet_log_buffer = []
        face_greet_running = True

        def read_face_greet_logs():
            global face_greet_log_buffer, face_greet_running
            try:
                while face_greet_running and face_greet_process is not None and face_greet_process.poll() is None:
                    line = face_greet_process.stdout.readline()
                    if line:
                        line = line.rstrip('\n')
                        face_greet_log_buffer.append(line)
                        if len(face_greet_log_buffer) > 200:
                            face_greet_log_buffer.pop(0)
                        socketio.emit('face_greet_log', {
                            'line': line,
                            'full_log': face_greet_log_buffer.copy()
                        })
                    else:
                        time.sleep(0.02)
            except Exception as e:
                print(f"[FaceGreet] 日志线程异常: {e}")
            finally:
                # 进程意外退出时同步状态
                if face_greet_running:
                    socketio.emit('face_greet_status', {
                        'status': 'stopped',
                        'message': '人脸识别进程已退出'
                    })

        face_greet_log_thread = threading.Thread(target=read_face_greet_logs, daemon=True)
        face_greet_log_thread.start()

        time.sleep(3)

        result = face_greet_process.poll()
        if result is not None:
            face_greet_running = False
            log_content = "\n".join(face_greet_log_buffer) if face_greet_log_buffer else "无日志"
            return jsonify({
                'success': False,
                'message': f'人脸识别启动失败 (返回码 {result})\n日志:\n{log_content}'
            }), 500

        socketio.emit('face_greet_status', {
            'status': 'started',
            'message': '人脸识别模块已启动'
        })
        return jsonify({
            'success': True,
            'message': '人脸识别模块已启动',
            'logs': face_greet_log_buffer.copy()
        })
    except Exception as e:
        face_greet_running = False
        face_greet_process = None
        return jsonify({'success': False, 'message': f'启动人脸识别失败：{str(e)}'}), 500


@app.route('/api/stop_face_greet', methods=['POST'])
def stop_face_greet():
    """停止人脸识别模块（等待相机资源释放）"""
    global face_greet_running, face_greet_process

    if not face_greet_running:
        return jsonify({'success': False, 'message': '人脸识别模块未运行'}), 400

    try:
        # ===== 等待进程退出（最多3秒） =====
        if face_greet_process is not None and face_greet_process.poll() is None:
            for _ in range(30):
                if face_greet_process.poll() is not None:
                    break
                time.sleep(0.1)

        # ===== 超时后强制杀死 =====
        if face_greet_process is not None and face_greet_process.poll() is None:
            _check_and_kill_face_greet_processes()

        # ===== 等待相机资源释放（关键！） =====
        time.sleep(2)

        face_greet_running = False
        face_greet_process = None

        socketio.emit('face_greet_status', {
            'status': 'stopped',
            'message': '人脸识别模块已停止，相机资源已释放'
        })
        return jsonify({
            'success': True,
            'message': '人脸识别已停止，相机资源已释放（可启动手势识别）'
        })
    except Exception as e:
        return jsonify({'success': False, 'message': f'停止人脸识别失败：{str(e)}'}), 500


@app.route('/api/face_greet_status', methods=['GET'])
def face_greet_status():
    """查询人脸识别模块状态"""
    running = face_greet_running and face_greet_process is not None and face_greet_process.poll() is None
    return jsonify({
        'running': running,
        'logs': face_greet_log_buffer.copy() if face_greet_log_buffer else []
    })


# ============================================================
#  手势识别模块 (g1_gesture_control.py 子进程)
# ============================================================

def _check_and_kill_gesture_control_processes():
    """清理手势识别进程 + 其他占用 RealSense 相机的进程 (SIGTERM 优先，避免相机卡死)。

    解决 "xioctl(VIDIOC_S_FMT) failed, errno=16 Device or resource busy" 问题：
    强杀正在流式传输的子进程会令 uvcvideo 不释放设备。改用 SIGTERM 让子进程
    优雅执行 pipeline.stop()，超时再 SIGKILL 兜底。
    """
    global gesture_control_process
    import glob

    # 1. 优雅停止已知占用脚本 (SIGTERM)
    for script in ['g1_gesture_control.py', 'g1_face_greet.py', 'face.py']:
        subprocess.run(['pkill', '-TERM', '-f', script], capture_output=True, timeout=5)

    # 2. 优雅停止占用 /dev/video* 的进程 (SIGTERM，非默认 SIGKILL)
    video_devices = glob.glob('/dev/video*')
    if video_devices:
        try:
            subprocess.run(
                ['fuser', '-k', '-TERM'] + video_devices,
                capture_output=True, text=True, timeout=5
            )
        except Exception:
            pass

    # 3. 跟踪的 gesture_control_process：SIGTERM → 轮询等待退出 → 超时 SIGKILL 兜底
    if gesture_control_process:
        _terminate_process_group(gesture_control_process, timeout=10)
        gesture_control_process = None

    # 4. 兜底：仍存活的游离进程强杀
    for script in ['g1_gesture_control.py', 'g1_face_greet.py', 'face.py']:
        subprocess.run(['pkill', '-9', '-f', script], capture_output=True, timeout=5)
    if video_devices:
        try:
            subprocess.run(
                ['fuser', '-k', '-9'] + video_devices,
                capture_output=True, text=True, timeout=5
            )
        except Exception:
            pass


@app.route('/api/start_gesture_control', methods=['POST'])
def start_gesture_control():
    """启动手势识别模块 (五模式: 控制跟随走近导航问候)"""
    global gesture_control_running, gesture_control_process
    global gesture_control_log_thread, gesture_control_log_buffer

    if gesture_control_running:
        return jsonify({'success': False, 'message': '手势识别模块已在运行中'}), 400

    # 与人脸识别共用 RealSense, 不可同时运行
    if face_greet_running:
        return jsonify({'success': False, 'message': '人脸识别正在运行, 请先停止 (相机占用冲突)'}), 400

    try:
        _check_and_kill_gesture_control_processes()
        time.sleep(0.3)

        try:
            data = request.get_json() or {}
        except Exception:
            data = {}
        network_interface = data.get('network_interface', 'eth0')

        env = os.environ.copy()
        env['PYTHONPATH'] = f"{os.path.expanduser('~/tang/WK/unitree_sdk2_python')}:{env.get('PYTHONPATH', '')}"
        env['PYTHONUNBUFFERED'] = '1'

        gesture_control_process = subprocess.Popen(
            ['python3.8', '-u', GESTURE_CONTROL_SCRIPT, network_interface],
            cwd=os.path.dirname(GESTURE_CONTROL_SCRIPT),
            env=env,
            stdin=subprocess.PIPE,   # 用于向子进程发送按键
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            preexec_fn=os.setsid,
        )

        gesture_control_log_buffer = []
        gesture_control_running = True

        def read_gesture_control_logs():
            global gesture_control_log_buffer, gesture_control_running
            try:
                while (gesture_control_running and gesture_control_process is not None
                       and gesture_control_process.poll() is None):
                    line = gesture_control_process.stdout.readline()
                    if line:
                        line = line.rstrip('\n')
                        gesture_control_log_buffer.append(line)
                        if len(gesture_control_log_buffer) > 200:
                            gesture_control_log_buffer.pop(0)
                        socketio.emit('gesture_control_log', {
                            'line': line,
                            'full_log': gesture_control_log_buffer.copy()
                        })
                    else:
                        time.sleep(0.02)
            except Exception as e:
                print(f"[GestureControl] 日志线程异常: {e}")
            finally:
                if gesture_control_running:
                    socketio.emit('gesture_control_status', {
                        'status': 'stopped',
                        'message': '手势识别进程已退出'
                    })

        gesture_control_log_thread = threading.Thread(target=read_gesture_control_logs, daemon=True)
        gesture_control_log_thread.start()

        time.sleep(3)

        result = gesture_control_process.poll()
        if result is not None:
            gesture_control_running = False
            log_content = "\n".join(gesture_control_log_buffer) if gesture_control_log_buffer else "无日志"
            return jsonify({
                'success': False,
                'message': f'手势识别启动失败 (返回码 {result})\n日志:\n{log_content}'
            }), 500

        socketio.emit('gesture_control_status', {
            'status': 'started',
            'message': '手势识别模块已启动'
        })
        return jsonify({
            'success': True,
            'message': '手势识别模块已启动',
            'logs': gesture_control_log_buffer.copy()
        })
    except Exception as e:
        gesture_control_running = False
        gesture_control_process = None
        return jsonify({'success': False, 'message': f'启动手势识别失败：{str(e)}'}), 500


@app.route('/api/stop_gesture_control', methods=['POST'])
def stop_gesture_control():
    """停止手势识别模块（等待相机资源释放）"""
    global gesture_control_running, gesture_control_process

    if not gesture_control_running:
        return jsonify({'success': False, 'message': '手势识别模块未运行'}), 400

    try:
        # ===== 先尝试优雅退出：发送 Q 按键 =====
        if gesture_control_process is not None and gesture_control_process.poll() is None:
            try:
                gesture_control_process.stdin.write('Q')
                gesture_control_process.stdin.flush()
                # 等待子进程自然退出（最多5秒，相机资源释放需要时间）
                for _ in range(50):
                    if gesture_control_process.poll() is not None:
                        break
                    time.sleep(0.1)
            except Exception:
                pass  # stdin 可能已关闭

        # ===== 超时后强制杀死 =====
        if gesture_control_process is not None and gesture_control_process.poll() is None:
            _check_and_kill_gesture_control_processes()
            time.sleep(1)  # 强杀后等待1秒确保相机释放

        gesture_control_running = False
        gesture_control_process = None

        socketio.emit('gesture_control_status', {
            'status': 'stopped',
            'message': '手势识别模块已停止，相机资源已释放'
        })
        return jsonify({
            'success': True,
            'message': '手势识别已停止，相机资源已释放（可启动人脸识别）'
        })
    except Exception as e:
        return jsonify({'success': False, 'message': f'停止手势识别失败：{str(e)}'}), 500


@app.route('/api/gesture_control_status', methods=['GET'])
def gesture_control_status():
    """查询手势识别模块状态"""
    global gesture_control_running, gesture_control_process, gesture_control_log_buffer
    running = (gesture_control_running and gesture_control_process is not None
               and gesture_control_process.poll() is None)
    return jsonify({
        'running': running,
        'logs': gesture_control_log_buffer.copy() if gesture_control_log_buffer else []
    })


@app.route('/api/gesture_send_key', methods=['POST'])
def gesture_send_key():
    """向前台运行的手势识别子进程 stdin 发送一个按键 (R/1/2/3/4/5/Q)"""
    global gesture_control_running, gesture_control_process
    data = request.get_json() or {}
    key = (data.get('key') or '').strip()
    if not key:
        return jsonify({'success': False, 'message': '缺少 key 参数'}), 400

    # 白名单: 仅允许这些按键, 防止注入异常控制字符
    allowed = {'r', 'R', '1', '2', '3', '4', '5', 'q', 'Q'}
    if key not in allowed:
        return jsonify({'success': False, 'message': f'不支持的按键: {key}'}), 400

    if not gesture_control_running or gesture_control_process is None:
        return jsonify({'success': False, 'message': '手势识别未运行'}), 400
    if gesture_control_process.poll() is not None:
        return jsonify({'success': False, 'message': '手势识别进程已退出'}), 400

    # ===== 检查 stdin 是否可用 =====
    if gesture_control_process.stdin is None:
        return jsonify({'success': False, 'message': '进程 stdin 管道未打开'}), 400

    try:
        gesture_control_process.stdin.write(key)
        gesture_control_process.stdin.flush()

        # ===== Q 退出按键特殊处理：等待进程退出并清理相机资源 =====
        if key.upper() == 'Q':
            # 等待子进程自然退出（最多5秒）
            for _ in range(50):
                if gesture_control_process.poll() is not None:
                    break
                time.sleep(0.1)

            # 超时后强制杀死
            if gesture_control_process.poll() is None:
                _check_and_kill_gesture_control_processes()

            # 清理状态
            gesture_control_running = False
            socketio.emit('gesture_control_status', {
                'status': 'stopped',
                'message': '手势识别已退出，相机资源已释放'
            })
            return jsonify({
                'success': True,
                'message': '手势识别已退出，相机资源已释放（可启动人脸识别）',
                'key': key
            })

        return jsonify({'success': True, 'message': f'已发送按键: {key}', 'key': key})
    except BrokenPipeError:
        return jsonify({'success': False, 'message': '进程 stdin 已关闭（进程已退出）'}), 400
    except Exception as e:
        return jsonify({'success': False, 'message': f'发送按键失败: {str(e)}'}), 500


@app.route('/api/start_exhibition', methods=['POST'])
def start_exhibition():
    """启动一键展览（保留原有 multi_nav_hys 演示路径）"""
    global exhibition_running, exhibition_process, exhibition_mode
    
    if exhibition_running:
        return jsonify({'success': False, 'message': '展览导航已经在运行中'}), 400

    if not navigation_running:
        return jsonify({'success': False, 'message': '请先启动导航功能'}), 400

    try:
        # 启动前先清理残留进程
        subprocess.run(['pkill', '-9', '-f', 'multi_nav_hys'], capture_output=True)
        subprocess.run(['pkill', '-9', '-f', 'multi_waypoint_nav'], capture_output=True)
        time.sleep(0.5)
        
        env = os.environ.copy()
        env['PYTHONPATH'] = f"{os.path.expanduser('~/tang/WK/unitree_sdk2_python')}:{env.get('PYTHONPATH', '')}"
        
        try:
            data = request.get_json() or {}
        except Exception:
            data = {}
        network_interface = data.get('network_interface', 'eth0')

        ok, loco_msg = _ensure_loco_running(network_interface)
        if not ok:
            return jsonify({'success': False, 'message': f'运动控制启动失败：{loco_msg}'}), 500

        log_path = os.path.join(EXHIBITION_PATH_DIR, '_legacy_exhibition.log')
        os.makedirs(EXHIBITION_PATH_DIR, exist_ok=True)
        with open(log_path, 'a', encoding='utf-8') as logf:
            logf.write(f"\n===== {time.strftime('%Y-%m-%d %H:%M:%S')} start_exhibition =====\n")
            exhibition_process = subprocess.Popen(
                ['python3.9', '/home/unitree/tang/WK/unitree_sdk2_python/example/g1/high_level/multi_nav_hys.py', network_interface],
                cwd=os.path.expanduser('~/tang/WK/unitree_sdk2_python/example/g1/high_level'),
                env=env,
                stdout=logf,
                stderr=subprocess.STDOUT,
                start_new_session=True
            )
        exhibition_mode = 'legacy'
        
        print("正在启动一键展览...")
        time.sleep(3)
        
        result = exhibition_process.poll() if exhibition_process is not None else 0
        if result is not None:
            tail = ''
            try:
                with open(log_path, 'r', encoding='utf-8', errors='replace') as f:
                    tail = ''.join(f.readlines()[-20:])
            except Exception:
                pass
            error_msg = f"一键展览启动失败，返回码: {result}\n日志尾部:\n{tail}"
            print(error_msg)
            exhibition_process = None
            exhibition_mode = None
            return jsonify({'success': False, 'message': error_msg}), 500
        
        exhibition_running = True
        socketio.emit('exhibition_status', {
            'status': 'started',
            'message': '一键展览已启动，机器人正在前往第一个站点'
        })
        return jsonify({'success': True, 'message': '一键展览启动成功'})
        
    except Exception as e:
        exhibition_running = False
        exhibition_process = None
        exhibition_mode = None
        return jsonify({'success': False, 'message': f'启动一键展览失败：{str(e)}'}), 500


@app.route('/api/stop_exhibition', methods=['POST'])
def stop_exhibition():
    """停止一键展览 / 导览执行器"""
    global exhibition_running, exhibition_process, exhibition_mode
    
    if not exhibition_running:
        return jsonify({'success': False, 'message': '展览导航未运行'}), 400
    
    try:
        if exhibition_mode == 'legacy':
            _stop_legacy_exhibition('一键展览已停止')
        else:
            _stop_tour_runner('导览已停止')
        return jsonify({'success': True, 'message': '展览导航已停止'})
    except Exception as e:
        return jsonify({'success': False, 'message': f'停止一键展览失败：{str(e)}'}), 500


# ==================== 展览与巡逻路径管理 API ====================

@app.route('/api/exhibition/get_current_position', methods=['GET'])
def get_current_position():
    """获取机器人当前位置（通过ROS TF）"""
    try:
        if not navigation_running:
            return jsonify({'success': False, 'message': '请先启动导航功能'}), 400
        
        import re
        
        g1nav_dir = os.path.expanduser('~/tang/WK/G1Nav2D')
        env = os.environ.copy()
        env['ROS_MASTER_URI'] = 'http://localhost:11311'
        
        try:
            print("[EXHIBITION] 尝试从 TF 获取 map->base_link 变换...")
            
            tf_result = subprocess.run(
                ['bash', '-c',
                 f"source {g1nav_dir}/devel/setup.bash && "
                 "timeout 2 rosrun tf tf_echo map base_link 2>&1"],
                cwd=g1nav_dir,
                env=env,
                capture_output=True,
                text=True,
                timeout=4
            )
            
            if tf_result.stdout and 'Translation' in tf_result.stdout:
                tf_match = re.search(
                    r'Translation:\s*\[([-\d.]+),\s*([-\d.]+),\s*([-\d.]+)\]',
                    tf_result.stdout
                )
                rot_match = re.search(
                    r'Rotation.*?Quaternion\s*\[([-\d.]+),\s*([-\d.]+),\s*([-\d.]+),\s*([-\d.]+)\]',
                    tf_result.stdout,
                    re.DOTALL
                )
                
                if tf_match:
                    x = float(tf_match.group(1))
                    y = float(tf_match.group(2))
                    
                    yaw = 0.0
                    if rot_match:
                        qx = float(rot_match.group(1))
                        qy = float(rot_match.group(2))
                        qz = float(rot_match.group(3))
                        qw = float(rot_match.group(4))
                        siny_cosp = 2 * (qw * qz + qx * qy)
                        cosy_cosp = 1 - 2 * (qy * qy + qz * qz)
                        yaw = math.atan2(siny_cosp, cosy_cosp)
                    
                    print(f"[EXHIBITION] ✅ TF 成功: X={x:.3f}, Y={y:.3f}, Yaw={yaw:.4f}")
                    
                    return jsonify({
                        'success': True,
                        'position': {
                            'x': x,
                            'y': y,
                            'yaw': yaw
                        },
                        'message': f'当前位置: ({x}, {y}, 航向: {math.degrees(yaw):.1f}°)'
                    })
            
            return jsonify({'success': False, 'message': '无法从TF获取位置，请确保导航已启动且RViz可显示机器人'}), 500
            
        except subprocess.TimeoutExpired:
            return jsonify({'success': False, 'message': '获取位置超时'}), 500
        except Exception as e:
            print(f"[EXHIBITION] 获取位置异常: {str(e)}")
            return jsonify({'success': False, 'message': f'获取位置异常: {str(e)}'}), 500
    except Exception as e:
        print(f"[EXHIBITION] 获取位置异常(外层): {str(e)}")
        return jsonify({'success': False, 'message': f'获取位置异常: {str(e)}'}), 500


@app.route('/api/exhibition/add_waypoint', methods=['POST'])
def add_waypoint():
    """添加一个路径点到当前编辑的路径（使用当前位置或手动输入）"""
    global current_editing_path
    
    try:
        data = request.get_json() or {}
        
        if data.get('use_current_position', False):
            if not navigation_running:
                return jsonify({'success': False, 'message': '请先启动导航功能以获取当前位置'}), 400
            
            import re as _re2
            g1nav_dir = os.path.expanduser('~/tang/WK/G1Nav2D')
            env = os.environ.copy()
            env['ROS_MASTER_URI'] = 'http://localhost:11311'
            
            tf_result = subprocess.run(
                ['bash', '-c',
                 f"source {g1nav_dir}/devel/setup.bash && "
                 "timeout 2 rosrun tf tf_echo map base_link 2>&1"],
                cwd=g1nav_dir,
                env=env,
                capture_output=True,
                text=True,
                timeout=4
            )
            
            if tf_result.stdout and 'Translation' in tf_result.stdout:
                tf_match = _re2.search(
                    r'Translation:\s*\[([-\d.]+),\s*([-\d.]+),\s*([-\d.]+)\]',
                    tf_result.stdout
                )
                rot_match = _re2.search(
                    r'Rotation.*?Quaternion\s*\[([-\d.]+),\s*([-\d.]+),\s*([-\d.]+),\s*([-\d.]+)\]',
                    tf_result.stdout,
                    _re2.DOTALL
                )
                
                if tf_match:
                    x = float(tf_match.group(1))
                    y = float(tf_match.group(2))
                    
                    yaw = 0.0
                    if rot_match:
                        qx = float(rot_match.group(1))
                        qy = float(rot_match.group(2))
                        qz = float(rot_match.group(3))
                        qw = float(rot_match.group(4))
                        siny_cosp = 2 * (qw * qz + qx * qy)
                        cosy_cosp = 1 - 2 * (qy * qy + qz * qz)
                        yaw = math.atan2(siny_cosp, cosy_cosp)
                else:
                    return jsonify({'success': False, 'message': '无法从TF解析位置数据'}), 500
            else:
                return jsonify({'success': False, 'message': '无法获取位置，请确保导航已启动且RViz可显示机器人'}), 500
        else:
            x = float(data.get('x', 0.0))
            y = float(data.get('y', 0.0))
            yaw = float(data.get('yaw', 0.0))
        
        action_id = int(data.get('action_id', 25))
        say_texts = data.get('say_texts', ['你好'])

        if not isinstance(say_texts, list):
            say_texts = [say_texts]

        task_type = data.get('task_type', 'arm')
        dance_id = data.get('dance_id', '')
        dance_duration = float(data.get('dance_duration', DANCE_CATALOG.get(str(data.get('dance_id', '')), {}).get('default_duration', 15)))

        waypoint = {
            'id': len(current_editing_path) + 1,
            'x': x,
            'y': y,
            'yaw': yaw,
            'action_id': action_id,
            'say_texts': say_texts,
            'task_type': task_type,
            'dance_id': dance_id,
            'dance_duration': dance_duration
        }
        
        current_editing_path.append(waypoint)
        
        socketio.emit('waypoint_added', {
            'waypoint': waypoint,
            'total': len(current_editing_path),
            'message': f'已添加第 {len(current_editing_path)} 个路径点'
        })
        
        return jsonify({
            'success': True,
            'message': f'已添加第 {len(current_editing_path)} 个路径点: ({x}, {y})',
            'waypoint': waypoint,
            'total_waypoints': len(current_editing_path)
        })
        
    except Exception as e:
        return jsonify({'success': False, 'message': f'添加路径点失败: {str(e)}'}), 500


@app.route('/api/exhibition/reposition_waypoint', methods=['POST'])
def reposition_waypoint():
    """重录定点：用当前 map->base_link 位姿覆盖指定路径点。"""
    global current_editing_path, current_editing_path_name, current_editing_path_filename
    try:
        data = request.get_json() or {}
        waypoint_id = int(data.get('id', -1))
        if waypoint_id < 1 or waypoint_id > len(current_editing_path):
            return jsonify({'success': False, 'message': f'无效的路径点ID: {waypoint_id}'}), 400
        pose = _capture_current_pose()
        idx = waypoint_id - 1
        wp = current_editing_path[idx]
        wp['x'] = pose['x']
        wp['y'] = pose['y']
        wp['yaw'] = pose['yaw']
        socketio.emit('waypoint_updated', {
            'waypoint': wp,
            'message': f'已用当前位置重录第 {waypoint_id} 个路径点'
        })
        saved_file = None
        if data.get('save'):
            filename = os.path.basename(data.get('filename') or current_editing_path_filename or '')
            if not filename:
                return jsonify({'success': False, 'message': '未关联路径文件，无法自动保存'}), 400
            name = data.get('path_name') or current_editing_path_name or os.path.splitext(filename)[0]
            saved_file, path_data = _save_exhibition_path_file(filename, name, current_editing_path)
            current_editing_path_name = path_data.get('name', name)
            current_editing_path_filename = filename
            socketio.emit('path_saved', {
                'name': current_editing_path_name,
                'file': saved_file,
                'message': f'重录已保存到路径 "{current_editing_path_name}"'
            })
        return jsonify({
            'success': True,
            'message': f'已用当前位置重录第 {waypoint_id} 个路径点: ({pose["x"]:.3f}, {pose["y"]:.3f})',
            'waypoint': wp,
            'saved_file': saved_file,
        })
    except RuntimeError as e:
        return jsonify({'success': False, 'message': str(e)}), 400
    except Exception as e:
        return jsonify({'success': False, 'message': f'重录路径点失败: {str(e)}'}), 500


@app.route('/api/exhibition/update_waypoint', methods=['POST'])
def update_waypoint():
    """更新指定路径点的信息"""
    global current_editing_path
    
    try:
        data = request.get_json() or {}
        waypoint_id = int(data.get('id', -1))
        
        if waypoint_id < 1 or waypoint_id > len(current_editing_path):
            return jsonify({'success': False, 'message': f'无效的路径点ID: {waypoint_id}'}), 400
        
        idx = waypoint_id - 1
        
        if 'x' in data:
            current_editing_path[idx]['x'] = float(data['x'])
        if 'y' in data:
            current_editing_path[idx]['y'] = float(data['y'])
        if 'yaw' in data:
            current_editing_path[idx]['yaw'] = float(data['yaw'])
        if 'action_id' in data:
            current_editing_path[idx]['action_id'] = int(data['action_id'])
        if 'say_texts' in data:
            say_texts = data['say_texts']
            if not isinstance(say_texts, list):
                say_texts = [say_texts]
            current_editing_path[idx]['say_texts'] = say_texts
        if 'task_type' in data:
            current_editing_path[idx]['task_type'] = data['task_type']
        if 'dance_id' in data:
            current_editing_path[idx]['dance_id'] = data['dance_id']
        if 'dance_duration' in data:
            current_editing_path[idx]['dance_duration'] = float(data['dance_duration'])
        
        socketio.emit('waypoint_updated', {
            'waypoint': current_editing_path[idx],
            'message': f'已更新第 {waypoint_id} 个路径点'
        })
        
        return jsonify({
            'success': True,
            'message': f'已更新第 {waypoint_id} 个路径点',
            'waypoint': current_editing_path[idx]
        })
        
    except Exception as e:
        return jsonify({'success': False, 'message': f'更新路径点失败: {str(e)}'}), 500


@app.route('/api/exhibition/delete_waypoint', methods=['POST'])
def delete_waypoint():
    """删除指定的路径点"""
    global current_editing_path
    
    try:
        data = request.get_json() or {}
        waypoint_id = int(data.get('id', -1))
        
        if waypoint_id < 1 or waypoint_id > len(current_editing_path):
            return jsonify({'success': False, 'message': f'无效的路径点ID: {waypoint_id}'}), 400
        
        idx = waypoint_id - 1
        removed = current_editing_path.pop(idx)
        
        for i, wp in enumerate(current_editing_path):
            wp['id'] = i + 1
        
        socketio.emit('waypoint_deleted', {
            'deleted_id': waypoint_id,
            'total': len(current_editing_path),
            'message': f'已删除第 {waypoint_id} 个路径点'
        })
        
        return jsonify({
            'success': True,
            'message': f'已删除第 {waypoint_id} 个路径点',
            'total_waypoints': len(current_editing_path)
        })
        
    except Exception as e:
        return jsonify({'success': False, 'message': f'删除路径点失败: {str(e)}'}), 500


@app.route('/api/exhibition/get_current_path', methods=['GET'])
def get_current_path():
    """获取当前正在编辑的路径"""
    return jsonify({
        'success': True,
        'path': current_editing_path,
        'total': len(current_editing_path)
    })


@app.route('/api/exhibition/clear_current_path', methods=['POST'])
def clear_current_path():
    """清空当前编辑的路径"""
    global current_editing_path
    
    current_editing_path = []
    
    socketio.emit('path_cleared', {
        'message': '已清空当前编辑的路径'
    })
    
    return jsonify({
        'success': True,
        'message': '已清空当前编辑的路径'
    })


@app.route('/api/exhibition/save_path', methods=['POST'])
def save_exhibition_path():
    """保存当前编辑的路径到文件（附带地图元数据）。"""
    global current_editing_path_name, current_editing_path_filename
    import re
    try:
        data = request.get_json() or {}
        path_name = data.get('name', '').strip()
        
        if not path_name:
            return jsonify({'success': False, 'message': '请输入路径名称'}), 400
        
        if not current_editing_path:
            return jsonify({'success': False, 'message': '当前路径为空，请先添加路径点'}), 400
        
        safe_name = re.sub(r'[^\w\u4e00-\u9fff\-]', '_', path_name)
        filename = f'{safe_name}.json'
        file_path, path_data = _save_exhibition_path_file(filename, path_name, current_editing_path)
        current_editing_path_name = path_data['name']
        current_editing_path_filename = filename
        
        socketio.emit('path_saved', {
            'name': path_name,
            'filename': filename,
            'file': file_path,
            'map_name': path_data.get('map_name'),
            'total_waypoints': len(current_editing_path),
            'message': f'路径 "{path_name}" 已保存，共 {len(current_editing_path)} 个站点'
        })
        
        return jsonify({
            'success': True,
            'message': f'路径 "{path_name}" 已保存成功',
            'file_path': file_path,
            'filename': filename,
            'map_name': path_data.get('map_name'),
            'total_waypoints': len(current_editing_path)
        })
        
    except Exception as e:
        return jsonify({'success': False, 'message': f'保存路径失败: {str(e)}'}), 500


@app.route('/api/exhibition/list_paths', methods=['GET'])
def list_exhibition_paths():
    """列出所有已保存的展览路径"""
    try:
        paths = []
        
        if os.path.exists(EXHIBITION_PATH_DIR):
            for file in sorted(os.listdir(EXHIBITION_PATH_DIR)):
                if file.endswith('.json') and not file.startswith('_'):
                    file_path = os.path.join(EXHIBITION_PATH_DIR, file)
                    try:
                        with open(file_path, 'r', encoding='utf-8') as f:
                            data = json.load(f)
                            file_stat = os.stat(file_path)
                            paths.append({
                                'name': data.get('name', file[:-5]),
                                'filename': file,
                                'file_path': file_path,
                                'total_waypoints': len(data.get('waypoints', [])),
                                'created_time': data.get('created_time', ''),
                                'updated_time': data.get('updated_time', ''),
                                'map_name': data.get('map_name'),
                                'map_matches': (not data.get('map_name') or not selected_map
                                                or data.get('map_name') == selected_map),
                                'modified_time': file_stat.st_mtime
                            })
                    except Exception as e:
                        print(f"读取路径文件失败 {file}: {e}")
        
        paths.sort(key=lambda x: x['modified_time'], reverse=True)
        
        return jsonify({
            'success': True,
            'paths': paths,
            'total': len(paths)
        })
        
    except Exception as e:
        return jsonify({'success': False, 'message': f'获取路径列表失败: {str(e)}'}), 500


@app.route('/api/exhibition/load_path', methods=['POST'])
def load_exhibition_path():
    """加载已保存的路径到编辑器"""
    global current_editing_path, current_editing_path_name, current_editing_path_filename
    
    try:
        data = request.get_json() or {}
        filename = os.path.basename(data.get('filename', ''))
        
        if not filename or filename.startswith('_'):
            return jsonify({'success': False, 'message': '请选择要加载的路径'}), 400
        
        file_path = os.path.join(EXHIBITION_PATH_DIR, filename)        
        if not os.path.exists(file_path):
            return jsonify({'success': False, 'message': f'路径文件不存在: {filename}'}), 400
        
        with open(file_path, 'r', encoding='utf-8') as f:
            path_data = json.load(f)
        
        current_editing_path = path_data.get('waypoints', [])
        current_editing_path_name = path_data.get('name', os.path.splitext(filename)[0])
        current_editing_path_filename = filename
        
        for i, wp in enumerate(current_editing_path):
            wp['id'] = i + 1
        
        mismatch = _path_map_mismatch(path_data)
        socketio.emit('path_loaded', {
            'name': current_editing_path_name,
            'filename': filename,
            'map_name': path_data.get('map_name'),
            'map_mismatch': mismatch,
            'waypoints': current_editing_path,
            'total': len(current_editing_path),
            'message': f'已加载路径 "{current_editing_path_name}"，共 {len(current_editing_path)} 个站点'
        })
        
        return jsonify({
            'success': True,
            'message': f'已加载路径，共 {len(current_editing_path)} 个站点',
            'path_name': current_editing_path_name,
            'filename': filename,
            'map_name': path_data.get('map_name'),
            'map_mismatch': mismatch,
            'waypoints': current_editing_path,
            'total': len(current_editing_path)
        })
        
    except Exception as e:
        return jsonify({'success': False, 'message': f'加载路径失败: {str(e)}'}), 500


@app.route('/api/exhibition/delete_path', methods=['POST'])
def delete_exhibition_path():
    """删除已保存的路径文件"""
    global current_editing_path_name, current_editing_path_filename
    try:
        data = request.get_json() or {}
        filename = os.path.basename(data.get('filename', ''))
        
        if not filename or filename.startswith('_'):
            return jsonify({'success': False, 'message': '请选择要删除的路径'}), 400
        
        file_path = os.path.join(EXHIBITION_PATH_DIR, filename)
        
        if not os.path.exists(file_path):
            return jsonify({'success': False, 'message': f'路径文件不存在: {filename}'}), 400
        
        os.remove(file_path)
        if filename == current_editing_path_filename:
            current_editing_path_filename = None
            current_editing_path_name = None
        
        socketio.emit('path_deleted', {
            'filename': filename,
            'message': f'已删除路径: {filename}'
        })
        
        return jsonify({
            'success': True,
            'message': f'已删除路径: {filename}'
        })
        
    except Exception as e:
        return jsonify({'success': False, 'message': f'删除路径失败: {str(e)}'}), 500


@app.route('/api/exhibition/run_saved_path', methods=['POST'])
def run_saved_path():
    """执行已保存路径：启动常驻导览执行器（scan 风格状态机）。"""
    global exhibition_running, exhibition_process, exhibition_mode, tour_status_cache, tour_log_handle

    if exhibition_running:
        return jsonify({'success': False, 'message': '展览导航已经在运行中'}), 400
    if not navigation_running:
        return jsonify({'success': False, 'message': '请先启动导航功能'}), 400

    try:
        data = request.get_json() or {}
        filename = os.path.basename(data.get('filename', ''))
        network_interface = data.get('network_interface', 'eth0')

        if not filename or filename.startswith('_'):
            return jsonify({'success': False, 'message': '请选择要执行的路径'}), 400

        file_path = os.path.join(EXHIBITION_PATH_DIR, filename)
        if not os.path.exists(file_path):
            return jsonify({'success': False, 'message': f'路径文件不存在: {filename}'}), 400

        with open(file_path, 'r', encoding='utf-8') as f:
            path_data = json.load(f)

        waypoints = _normalize_waypoints(path_data.get('waypoints', []))
        if not waypoints:
            return jsonify({'success': False, 'message': '路径中没有有效站点'}), 400

        mismatch = _path_map_mismatch(path_data)
        if mismatch and not bool(data.get('force')):
            return jsonify({
                'success': False,
                'message': f'{mismatch}。如确认继续，请传 force=true。',
                'map_mismatch': mismatch
            }), 409

        repeat_count = int(data.get('repeat_count', 1))
        if repeat_count < 0:
            repeat_count = 1
        repeat_interval = max(0.0, float(data.get('repeat_interval', 10.0)))
        max_speed = float(data.get('max_speed', 0.0) or 0.0)
        dry_run = bool(data.get('dry_run', False))

        ok, loco_msg = (True, '模拟执行不启动运控') if dry_run else _ensure_loco_running(network_interface)
        if not ok:
            return jsonify({'success': False, 'message': f'运动控制启动失败：{loco_msg}'}), 500

        os.makedirs(EXHIBITION_PATH_DIR, exist_ok=True)
        subprocess.run(['pkill', '-9', '-f', 'exhibition_tour_runner.py'], capture_output=True)
        time.sleep(0.3)
        try:
            os.remove(TOUR_STATUS_FILE)
        except OSError:
            pass

        payload = {
            'waypoints': waypoints,
            'options': {
                'repeat_count': repeat_count,
                'repeat_interval': repeat_interval,
                'max_speed': max_speed,
                'scan_safety': False,
            },
            'dry_run': dry_run,
        }
        if _tour_write_cmd('start', payload) is None:
            return jsonify({'success': False, 'message': '写入导览命令失败'}), 500

        env = os.environ.copy()
        env['PYTHONPATH'] = f"{os.path.expanduser('~/tang/WK/unitree_sdk2_python')}:{env.get('PYTHONPATH', '')}"
        env['PYTHONUNBUFFERED'] = '1'

        if tour_log_handle:
            try:
                tour_log_handle.close()
            except Exception:
                pass
        tour_log_handle = open(TOUR_LOG_FILE, 'a', encoding='utf-8')
        tour_log_handle.write(
            f"\n===== {time.strftime('%Y-%m-%d %H:%M:%S')} run_saved_path "
            f"file={filename} repeat={repeat_count} interval={repeat_interval} "
            f"dry_run={dry_run} =====\n"
        )
        tour_log_handle.flush()

        args = [
            'python3.9', '-u', TOUR_RUNNER_SCRIPT,
            network_interface,
            '--cmd-file', TOUR_CMD_FILE,
            '--status-file', TOUR_STATUS_FILE,
        ]
        if dry_run:
            args.append('--dry-run')

        exhibition_process = subprocess.Popen(
            args,
            cwd=os.path.expanduser('~/tang/WK/unitree_sdk2_python/example/g1/high_level'),
            env=env,
            stdout=tour_log_handle,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        exhibition_mode = 'runner'
        exhibition_running = True
        tour_status_cache = {}

        deadline = time.time() + 6.0
        status = None
        while time.time() < deadline:
            if exhibition_process is None or exhibition_process.poll() is not None:
                break
            status = _tour_read_status()
            if status:
                break
            time.sleep(0.3)

        if exhibition_process is None or exhibition_process.poll() is not None:
            tail = ''
            try:
                with open(TOUR_LOG_FILE, 'r', encoding='utf-8', errors='replace') as f:
                    tail = ''.join(f.readlines()[-25:])
            except Exception:
                pass
            exhibition_running = False
            exhibition_mode = None
            exhibition_process = None
            return jsonify({
                'success': False,
                'message': f'导览执行器启动失败\n日志尾部:\n{tail}'
            }), 500

        if (status or {}).get('state') == 'error':
            msg = (status or {}).get('message', '导览执行器初始化失败')
            _stop_tour_runner('导览启动失败', graceful_wait=0.5)
            return jsonify({'success': False, 'message': msg}), 500

        path_name = path_data.get('name', filename)
        socketio.emit('exhibition_status', {
            'status': 'started',
            'message': f'正在执行路径 "{path_name}"，共 {len(waypoints)} 个站点'
                       + (f'，循环 {repeat_count} 次' if repeat_count != 1 else '')
                       + ('（模拟执行，不移动）' if dry_run else ''),
            'path_name': path_name,
            'repeat_count': repeat_count,
            'dry_run': dry_run,
        })
        return jsonify({
            'success': True,
            'message': f'导览已启动，共 {len(waypoints)} 个站点',
            'path_name': path_name,
            'repeat_count': repeat_count,
            'repeat_interval': repeat_interval,
            'dry_run': dry_run,
            'state': (status or {}).get('state', 'starting'),
        })

    except Exception as e:
        if exhibition_process is not None and exhibition_process.poll() is None:
            try:
                exhibition_process.kill()
            except Exception:
                pass
        exhibition_running = False
        exhibition_process = None
        exhibition_mode = None
        return jsonify({'success': False, 'message': f'执行展览路径失败: {str(e)}'}), 500


def _wait_tour_state(target_states, timeout=0.8):
    """等待执行器状态落到目标集合，让暂停/继续接口返回即确定。"""
    deadline = time.time() + timeout
    while time.time() < deadline:
        status = _tour_read_status() or {}
        if status.get('state') in target_states:
            return status
        time.sleep(0.1)
    return _tour_read_status() or {}


@app.route('/api/exhibition/pause_running_path', methods=['POST'])
def pause_running_path():
    if not _tour_runner_active():
        return jsonify({'success': False, 'message': '当前没有可暂停的导览'}), 400
    _tour_write_cmd('pause')
    _wait_tour_state({'paused', 'paused_localization'}, timeout=0.8)
    socketio.emit('exhibition_status', {'status': 'paused', 'message': '导览已暂停'})
    return jsonify({'success': True, 'message': '导览已暂停'})


@app.route('/api/exhibition/resume_running_path', methods=['POST'])
def resume_running_path():
    if not _tour_runner_active():
        return jsonify({'success': False, 'message': '当前没有可继续的导览'}), 400
    _tour_write_cmd('resume')
    _wait_tour_state({'traveling', 'turning', 'acting', 'waiting_interval', 'recovering'}, timeout=0.8)
    socketio.emit('exhibition_status', {'status': 'resumed', 'message': '导览已继续'})
    return jsonify({'success': True, 'message': '导览已继续'})


@app.route('/api/exhibition/skip_current', methods=['POST'])
def skip_current():
    if not _tour_runner_active():
        return jsonify({'success': False, 'message': '当前没有正在执行的导览'}), 400
    _tour_write_cmd('skip')
    socketio.emit('exhibition_status', {'status': 'skipped', 'message': '已请求跳过当前站点/讲解'})
    return jsonify({'success': True, 'message': '已请求跳过当前站点/讲解'})


@app.route('/api/exhibition/tour_status', methods=['GET'])
def tour_status():
    status = _tour_read_status() or tour_status_cache
    return jsonify({
        'success': True,
        'active': _tour_runner_active(),
        'mode': exhibition_mode,
        'status': status,
    })


@app.route('/api/exhibition/stop_running_path', methods=['POST'])
def stop_running_path():
    """中断/停止正在执行的展览路径（优雅停止，不杀导航栈）。"""
    if not exhibition_running:
        return jsonify({'success': False, 'message': '当前没有正在执行的展览路径'}), 400

    try:
        print("[EXHIBITION] 正在中断展览路径执行...")
        if exhibition_mode == 'legacy':
            _stop_legacy_exhibition('展览路径已中断/停止')
        else:
            _stop_tour_runner('✅ 展览路径已成功中断/停止')
        return jsonify({
            'success': True,
            'message': '✅ 展览路径已成功中断/停止（导航栈保持运行）',
            'stopped_by_user': True
        })
    except Exception as e:
        print(f"[EXHIBITION] 中断路径失败: {str(e)}")
        import traceback
        traceback.print_exc()
        return jsonify({'success': False, 'message': f'中断路径失败: {str(e)}'}), 500


def generate_navigation_script(waypoints, network_interface):
    """生成导航脚本的Python代码"""
    
    waypoints_str = '[\n'
    for wp in waypoints:
        say_text = json.dumps(wp['say_texts'][0] if wp['say_texts'] else '你好', ensure_ascii=False)
        task_type = wp.get('task_type', 'arm')
        dance_id = wp.get('dance_id', '')
        dance_keys = wp.get('dance_keys') or DANCE_CATALOG.get(dance_id, {}).get('keys', [])
        dance_keys_repr = repr(dance_keys)
        dance_duration = wp.get('dance_duration', DANCE_CATALOG.get(dance_id, {}).get('default_duration', 15))
        waypoints_str += f'''   {{"x": {wp["x"]}, "y": {wp["y"]}, "yaw": {wp["yaw"]}, "action_id": {wp["action_id"]}, "say_text": {say_text}, "task_type": "{task_type}", "dance_id": "{dance_id}", "dance_keys": {dance_keys_repr}, "dance_duration": {dance_duration}}},\n'''
    waypoints_str += ']'
    
    script = f'''#!/usr/bin/env python3
import rospy
import actionlib
import threading
import time
import math
import tf
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import Path
from geometry_msgs.msg import Twist
from std_srvs.srv import Empty
from tf.transformations import quaternion_from_euler, euler_from_quaternion
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher
from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient
from unitree_sdk2py.g1.arm.g1_arm_action_client import G1ArmActionClient, action_map
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
from unitree_sdk2py.idl.unitree_go.msg.dds_ import WirelessController_

current_global_pose = {{"x": 0.0, "y": 0.0, "yaw": 0.0}}
pose_lock = threading.Lock()

# 虚拟遥控器键位 -> bit 映射（与主程序 RemoteState.KEY_MAP 一致）
VR_KEY_BITS = {{"R1": 0, "L1": 1, "Start": 2, "Select": 3, "R2": 4, "L2": 5, "F1": 6, "F3": 7, "A": 8, "B": 9, "X": 10, "Y": 11, "Up": 12, "Right": 13, "Down": 14, "Left": 15}}

class RobotController:
    def __init__(self, network_interface):
        rospy.loginfo("正在初始化语音和动作系统...")
        ChannelFactoryInitialize(0, network_interface)
        self.audio_client = AudioClient()
        self.audio_client.Init()
        self.audio_client.SetTimeout(10.0)
        self.arm_client = G1ArmActionClient()
        self.arm_client.Init()
        self._wakeup_audio()
        self.global_plan_length = 0
        self.loco_client = LocoClient()
        self.loco_client.SetTimeout(10.0)
        self.loco_client.Init()
        rospy.Subscriber("/move_base/GlobalPlanner/plan", Path, self._path_callback)
        self.cmd_vel_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
        # 虚拟遥控器发布器（用于触发舞蹈组合键），持续 100Hz 发布 rt/wirelesscontroller
        self.vr_keys = 0
        self.vr_lock = threading.Lock()
        self.vr_publisher = ChannelPublisher("rt/wirelesscontroller", WirelessController_)
        self.vr_publisher.Init()
        self.vr_running = True
        self.vr_thread = threading.Thread(target=self._vr_publish_loop, daemon=True)
        self.vr_thread.start()
        rospy.loginfo("✅ 语音和动作系统初始化完成")

    def _path_callback(self, msg: Path):
        self.global_plan_length = len(msg.poses)

    def _wakeup_audio(self):
        rospy.loginfo("🔊 正在唤醒音频硬件...")
        for i in range(10):
            try:
                self.audio_client.GetVolume()
                rospy.loginfo("✅ 音频服务已连接")
                break
            except:
                rospy.logwarn(f"⏳ 等待音频服务... ({{i+1}}/10)")
                time.sleep(1)
        self.audio_client.SetVolume(100)
        time.sleep(0.5)
        rospy.loginfo("✅ 音频硬件唤醒完成")

    def speak(self, text):
        try:
            rospy.loginfo(f"🔊 说: {{text}}")
            self.audio_client.TtsMaker(text, 0)
        except Exception as e:
            rospy.logerr(f"语音播放失败: {{e}}")

    def perform_interaction(self, text, action_id):
        rospy.loginfo(f"🤖 执行动作 ID: {{action_id}}")
        action_name_map = {{
            0: "release arm", 1: "shake hand", 2: "high five", 3: "hug",
            4: "high wave", 5: "clap", 6: "face wave", 7: "left kiss",
            8: "heart", 9: "right heart", 10: "hands up", 11: "x-ray",
            12: "right hand up", 13: "reject", 14: "right kiss",
            15: "two-hand kiss"
        }}
        action_name = action_name_map.get(action_id)
        if not action_name:
            rospy.logerr(f"无效的动作 ID: {{action_id}}")
            return
        try:
            self.arm_client.ExecuteAction(action_map.get(action_name))
            time.sleep(2.0)
        except Exception as e:
            rospy.logerr(f"动作执行失败: {{e}}")

        rospy.loginfo(f"🎤 播放: {{text}}")
        self.speak(text)
        
        estimated_speech_time = len(text) * 0.195
        rospy.loginfo(f"⏳ 预计讲解时长: {{estimated_speech_time:.1f}} 秒，正在等待讲解结束...")
        time.sleep(estimated_speech_time)

        rospy.loginfo("🔄 讲解结束，正在复位手臂...")
        try:
            self.arm_client.ExecuteAction(99)
            time.sleep(3.0)
        except Exception as e:
            rospy.logerr(f"复位失败: {{e}}")

    def _vr_publish_loop(self):
        """100Hz 持续发布 rt/wirelesscontroller（组合键通过 vr_keys 状态触发）"""
        rate = rospy.Rate(100)
        while self.vr_running and not rospy.is_shutdown():
            try:
                with self.vr_lock:
                    keys = self.vr_keys
                msg = WirelessController_(lx=0.0, ly=0.0, rx=0.0, ry=0.0, keys=keys)
                self.vr_publisher.Write(msg)
            except Exception as e:
                rospy.logwarn(f"虚拟遥控器发布错误: {{e}}")
            rate.sleep()

    def _vr_press_keys(self, key_names, hold=0.2):
        """按下并保持组合键 hold 秒后释放（触发某支舞的组合键信号）"""
        bits = 0
        for name in key_names:
            bits |= (1 << VR_KEY_BITS.get(name, 0))
        with self.vr_lock:
            self.vr_keys |= bits
        rospy.loginfo(f"🎹 按下组合键 {{key_names}} (0x{{bits:04x}})")
        time.sleep(hold)
        with self.vr_lock:
            self.vr_keys &= ~bits
        rospy.loginfo(f"🎹 释放组合键 {{key_names}}")

    def perform_dance(self, dance_id, dance_keys, duration):
        """执行舞蹈：进舞蹈模式 -> 触发舞种 -> 阻塞等待 -> 安全中断 -> 恢复走路模式。
        全程阻塞，本函数返回前不会前往下一航点，确保任务串行。"""
        if not dance_keys:
            rospy.logwarn(f"⚠️ 舞种 {{dance_id}} 无组合键定义，跳过舞蹈")
            return
        rospy.loginfo(f"💃 开始舞蹈: {{dance_id}} (组合键 {{dance_keys}}, 时长 {{duration:.1f}}s)")

        # 1. 进入舞蹈模式 (FSM 503, 等价于遥控器 R1+B)
        try:
            code = self.loco_client.SetFsmId(503)
            rospy.loginfo(f"🔄 SetFsmId(503 舞蹈模式) 返回码: {{code}}")
        except Exception as e:
            rospy.logerr(f"进入舞蹈模式失败: {{e}}")
        time.sleep(1.0)

        # 2. 触发具体舞种（发送组合键）
        self._vr_press_keys(dance_keys, hold=0.3)

        # 3. 阻塞等待舞蹈播放（保证串行）
        rospy.loginfo(f"⏳ 舞蹈播放中，等待 {{duration:.1f}}s ...")
        time.sleep(duration)

        # 4. 安全中断（双击 Start，确保舞蹈停止）
        rospy.loginfo("🛑 舞蹈时长到，发送紧急中断（双击 Start）")
        for _ in range(2):
            self._vr_press_keys(["Start"], hold=0.15)
            time.sleep(0.15)

        # 5. 恢复走路模式 (FSM 501)，让 move_base 可重新接管底盘前往下一站
        try:
            code = self.loco_client.SetFsmId(501)
            rospy.loginfo(f"🔄 SetFsmId(501 常规走路) 返回码: {{code}}")
        except Exception as e:
            rospy.logerr(f"恢复走路模式失败: {{e}}")
        time.sleep(1.0)
        rospy.loginfo("✅ 舞蹈执行完毕，已恢复走路模式，准备前往下一站")

    def rotate_to_yaw(self, target_yaw, listener):
        rospy.loginfo(f"🔄 开始原地旋转修正航向至: {{math.degrees(target_yaw):.1f}}°")
        rate = rospy.Rate(20)
        
        while not rospy.is_shutdown():
            try:
                (trans, rot) = listener.lookupTransform("/map", "/base_link", rospy.Time(0))
                current_yaw = euler_from_quaternion(rot)[2]
                
                yaw_diff = math.atan2(math.sin(target_yaw - current_yaw), math.cos(target_yaw - current_yaw))
                
                if abs(yaw_diff) < 0.1:
                    rospy.loginfo("✅ 航向对齐完成")
                    break
                
                cmd_wz = max(-0.6, min(0.6, yaw_diff * 1.5))
                
                twist_msg = Twist()
                twist_msg.angular.z = cmd_wz
                self.cmd_vel_pub.publish(twist_msg)
                
            except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
                pass
            
            rate.sleep()
        
        self.cmd_vel_pub.publish(Twist())
        time.sleep(0.1)


def set_fast_params():
    rospy.set_param('/move_base/TebLocalPlannerROS/max_vel_x', 0.8)
    rospy.set_param('/move_base/TebLocalPlannerROS/max_vel_theta', 0.8)
    rospy.set_param('/move_base/TebLocalPlannerROS/acc_lim_x', 0.8)
    rospy.set_param('/move_base/TebLocalPlannerROS/acc_lim_theta', 0.7)
    rospy.set_param('/move_base/TebLocalPlannerROS/path_distance_bias', 60.0)
    rospy.set_param('/move_base/TebLocalPlannerROS/goal_distance_bias', 20.0)
    rospy.set_param('/move_base/TebLocalPlannerROS/xy_goal_tolerance', 0.05)
    rospy.set_param('/move_base/TebLocalPlannerROS/yaw_goal_tolerance', 0.05)
    rospy.set_param('/move_base/TebLocalPlannerROS/min_turning_radius', 0.0)
    rospy.set_param('/move_base/TebLocalPlannerROS/weight_optimaltime', 1.0)

def set_slow_params():
    rospy.set_param('/move_base/TebLocalPlannerROS/max_vel_x', 0.6)
    rospy.set_param('/move_base/TebLocalPlannerROS/max_vel_theta', 1.0)
    rospy.set_param('/move_base/TebLocalPlannerROS/acc_lim_x', 0.5)
    rospy.set_param('/move_base/TebLocalPlannerROS/acc_lim_theta', 0.8)
    rospy.set_param('/move_base/TebLocalPlannerROS/min_turning_radius', 0.0)
    rospy.set_param('/move_base/TebLocalPlannerROS/max_vel_x_backwards', 0.0)
    rospy.set_param('/move_base/TebLocalPlannerROS/xy_goal_tolerance', 0.2)
    rospy.set_param('/move_base/TebLocalPlannerROS/yaw_goal_tolerance', 0.2)


def force_robot_stop(robot_controller_instance):
    rospy.logwarn("🛑 强制接管控制...")
    try:
        robot_controller_instance.loco_client.StopMove()
        stop_msg = Twist()
        for _ in range(10):
            robot_controller_instance.cmd_vel_pub.publish(stop_msg)
            time.sleep(0.02)
        rospy.loginfo("🛑 SDK StopMove 指令已发送")
    except Exception as e:
        rospy.logerr(f"SDK 停止指令发送失败: {{e}}")
    time.sleep(0.1)


def navigate_to_waypoints(waypoints, robot_controller):
    client = actionlib.SimpleActionClient('move_base', MoveBaseAction)
    rospy.loginfo("等待move_base服务器启动...")
    client.wait_for_server()

    clear_costmaps_service = rospy.ServiceProxy('/move_base/clear_costmaps', Empty)
    
    rospy.set_param('/move_base/DWAPlannerROS/yaw_goal_tolerance', 0.4)
    rospy.set_param('/move_base/DWAPlannerROS/max_rot_vel', 0.6)
    rospy.set_param('/move_base/DWAPlannerROS/min_rot_vel', 0.2)
    rospy.set_param('/move_base/DWAPlannerROS/acc_lim_theta', 0.2)
    rospy.set_param('/move_base/DWAPlannerROS/path_distance_bias', 40.0)
    rospy.set_param('/move_base/DWAPlannerROS/goal_distance_bias', 15.0)
    rospy.set_param('/move_base/planner_patience', 30.0)
    rospy.set_param('/move_base/planner_frequency', 2.0)

    listener = tf.TransformListener()
    base_frame = "/base_link" 
    map_frame = "/map"
    
    STOP_YAW_TOLERANCE = 3.14

    for idx, waypoint in enumerate(waypoints):
        rospy.loginfo("⏳ 获取机器人在地图中的真实初始位置...")
        try:
            listener.waitForTransform(map_frame, base_frame, rospy.Time(), rospy.Duration(4.0))
            (trans, rot) = listener.lookupTransform(map_frame, base_frame, rospy.Time(0))
            with pose_lock:
                current_global_pose["x"] = trans[0]
                current_global_pose["y"] = trans[1]
            rospy.loginfo(f"📍 初始全局位置: ({{current_global_pose['x']:.2f}}, {{current_global_pose['y']:.2f}})")
        except Exception as e:
            rospy.logerr(f"❌ 无法获取 TF 变换: {{e}}")
            continue

        start_dist = math.sqrt(
            (waypoint["x"] - current_global_pose["x"]) ** 2 + 
            (waypoint["y"] - current_global_pose["y"]) ** 2
        )
        
        if start_dist < 1.0:
            STOP_DISTANCE = 0.1
        else:
            STOP_DISTANCE = 0.2
            
        SLOWDOWN_DISTANCE = 1.5

        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = "map"
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = waypoint["x"]
        goal.target_pose.pose.position.y = waypoint["y"]
        goal.target_pose.pose.position.z = 0.0

        q = quaternion_from_euler(0, 0, waypoint["yaw"])
        goal.target_pose.pose.orientation.x = q[0]
        goal.target_pose.pose.orientation.y = q[1]
        goal.target_pose.pose.orientation.z = q[2]
        goal.target_pose.pose.orientation.w = q[3]

        rospy.loginfo(f"发送第{{idx+1}}个目标: ({{waypoint['x']}}, {{waypoint['y']}}, yaw: {{waypoint['yaw']:.2f}})")
        
        set_fast_params()
        client.send_goal(goal)

        start_time = time.time()
        last_spoke_time = 0.0
        speak_interval = 10.0
        obstacle_start_time = 0.0 
        map_cleared = False
        is_fast_mode = True
        slowdown_switched = False
        
        while not rospy.is_shutdown():
            state = client.get_state()
            elapsed = time.time() - start_time
            now = time.time()

            def handle_arrival(reason):
                rospy.loginfo(f"✅ {{reason}}：触发第{{idx+1}}个点停止流程")
                client.cancel_goal()
                force_robot_stop(robot_controller)
                
                try:
                    (trans, rot) = listener.lookupTransform(map_frame, base_frame, rospy.Time(0))
                    current_yaw = euler_from_quaternion(rot)[2]
                    yaw_diff = math.atan2(math.sin(waypoint["yaw"] - current_yaw), math.cos(waypoint["yaw"] - current_yaw))
                    
                    if abs(yaw_diff) > 0.15:
                        robot_controller.rotate_to_yaw(waypoint["yaw"], listener)
                except:
                    pass
                
                say_text = waypoint.get("say_text", "你好")
                action_id = waypoint.get("action_id", 25)
                task_type = waypoint.get("task_type", "arm")

                if task_type == "dance":
                    dance_id = waypoint.get("dance_id", "")
                    dance_keys = waypoint.get("dance_keys", [])
                    dance_duration = float(waypoint.get("dance_duration", 15))
                    robot_controller.perform_dance(dance_id, dance_keys, dance_duration)
                    if say_text:
                        robot_controller.speak(say_text)
                        time.sleep(max(2.0, len(say_text) * 0.195))
                elif task_type == "voice_only":
                    if say_text:
                        robot_controller.speak(say_text)
                        time.sleep(max(2.0, len(say_text) * 0.195))
                else:
                    robot_controller.perform_interaction(say_text, action_id)
                
                rospy.loginfo("🎯 讲解与动作执行完毕，准备前往下一站")
                return True

            if state == actionlib.GoalStatus.ACTIVE:
                try:
                    (trans, rot) = listener.lookupTransform(map_frame, base_frame, rospy.Time(0))
                    cur_x = trans[0]
                    cur_y = trans[1]
                    current_yaw = euler_from_quaternion(rot)[2]
                    
                    with pose_lock:
                        current_global_pose["x"] = cur_x
                        current_global_pose["y"] = cur_y
                        current_global_pose["yaw"] = current_yaw

                    distance_to_goal = math.sqrt(
                        (waypoint["x"] - cur_x) ** 2 + 
                        (waypoint["y"] - cur_y) ** 2
                    )
                    
                    yaw_diff = math.atan2(
                        math.sin(waypoint["yaw"] - current_yaw), 
                        math.cos(waypoint["yaw"] - current_yaw)
                    )

                    if is_fast_mode and distance_to_goal < SLOWDOWN_DISTANCE and not slowdown_switched:
                        rospy.loginfo(f"📏 距离目标 {{distance_to_goal:.2f}}m，切换到慢速模式")
                        set_slow_params()
                        is_fast_mode = False
                        slowdown_switched = True
                    
                    if elapsed > 0.8 and distance_to_goal < STOP_DISTANCE:
                        if handle_arrival(f"物理距离达标 (Dist: {{distance_to_goal:.2f}}m)"):
                            break

                except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
                    pass

                if elapsed > 0.8: 
                    if robot_controller.global_plan_length == 0:
                        if obstacle_start_time == 0.0:
                            obstacle_start_time = now
                        
                        if now - obstacle_start_time > 1.5: 
                            if now - last_spoke_time > speak_interval:
                                robot_controller.speak("请让一让我")
                                last_spoke_time = now
                            
                            if (not map_cleared):
                                rospy.loginfo("🧹 尝试清除代价地图...")
                                try:
                                    clear_costmaps_service()
                                    map_cleared = True
                                except Exception as e:
                                    rospy.logerr(f"清除代价地图失败: {{e}}")
                    else:
                        if obstacle_start_time != 0.0:
                            rospy.loginfo("✅ 路径已恢复")
                            obstacle_start_time = 0.0
                            map_cleared = False

            if state == actionlib.GoalStatus.SUCCEEDED:
                if handle_arrival("Move_base 判定到达"):
                    break

            if state == actionlib.GoalStatus.ABORTED:
                rospy.logwarn(f"⚠️ 第{{idx+1}}个目标导航失败，跳过")
                robot_controller.speak("无法到达该目标位置，即将前往下一位置")
                time.sleep(3.0)
                break

            rospy.sleep(0.01) 

if __name__ == '__main__':
    try:
        rospy.init_node('multi_waypoint_nav')

        network_interface = '{network_interface}'
        robot_controller = RobotController(network_interface)

        rospy.sleep(1.0)
        robot_controller.speak("启动成功")

        waypoints = {waypoints_str}

        navigate_to_waypoints(waypoints, robot_controller)
        
        robot_controller.speak("展览巡逻完成")

    except rospy.ROSInterruptException:
        rospy.loginfo("导航脚本被中断")
'''
    
    return script


@app.route('/api/map_origin', methods=['GET'])
def get_current_map_origin():
    """获取当前选择地图的原点信息"""
    global selected_map

    if selected_map and selected_map in MAP_ORIGINS:
        origin_info = MAP_ORIGINS[selected_map]
        return jsonify({
            'success': True,
            'map_name': selected_map,
            'origin': {
                'x': origin_info['x'],
                'y': origin_info['y']
            },
            'description': origin_info.get('desc', ''),
            'message': f'📍 当前地图 [{selected_map}] 原点: ({origin_info["x"]}, {origin_info["y"]})'
        })
    elif selected_map:
        try:
            yaml_path = f'/home/unitree/tang/map/{selected_map}.yaml'
            with open(yaml_path, 'r') as f:
                content = f.read()
            import re
            match = re.search(r'origin:\s*\[([-\d.]+),\s*([-\d.]+)', content)
            if match:
                return jsonify({
                    'success': True,
                    'map_name': selected_map,
                    'origin': {
                        'x': float(match.group(1)),
                        'y': float(match.group(2))
                    },
                    'description': f'{selected_map} (从yaml动态读取)',
                    'message': f'📍 地图 [{selected_map}] 原点: ({float(match.group(1))}, {float(match.group(2))})'
                })
        except Exception as e:
            pass
        return jsonify({
            'success': False,
            'map_name': selected_map,
            'origin': None,
            'message': f'⚠️ 无法读取地图 [{selected_map}] 的原点信息'
        }), 404
    else:
        return jsonify({
            'success': False,
            'map_name': None,
            'origin': None,
            'message': '⚠️ 未选择任何地图，请先在"保存地图"模块选择导航地图'
        }), 400


@app.route('/api/pcd_files', methods=['GET'])
def list_pcd_files():
    """获取所有可用的 PCD 文件列表"""
    try:
        pcds = list_available_pcds()
        
        # 获取当前地图对应的 PCD 信息
        current_pcd_path, current_source_type, current_message = get_pcd_path_for_map(selected_map)
        current_pcd_info = {
            'path': current_pcd_path,
            'filename': os.path.basename(current_pcd_path) if current_pcd_path else None,
            'source_type': current_source_type,
            'message': current_message
        }
        if current_pcd_path and os.path.exists(current_pcd_path):
            current_pcd_info['size_mb'] = round(os.path.getsize(current_pcd_path) / (1024 * 1024), 2)
            import datetime
            current_pcd_info['modified'] = datetime.datetime.fromtimestamp(
                os.path.getmtime(current_pcd_path)
            ).strftime('%Y-%m-%d %H:%M')
        
        return jsonify({
            'success': True,
            'current_map': selected_map,
            'current_pcd': current_pcd_info,
            'available_pcds': pcds,
            'pcd_dir': PCD_DIR,
            'total_count': len(pcds),
            'message': f'📦 共找到 {len(pcds)} 个 PCD 文件'
        })
    
    except Exception as e:
        return jsonify({
            'success': False,
            'error': str(e),
            'message': f'❌ 获取 PCD 列表失败: {str(e)}'
        }), 500


@app.route('/api/pcd_check', methods=['POST'])
def check_pcd_for_map():
    """检查指定地图的 PCD 文件状态"""
    try:
        data = request.get_json() or {}
        map_name = data.get('map_name', selected_map)
        
        if not map_name:
            return jsonify({
                'success': False,
                'message': '❌ 未指定地图名称'
            }), 400
        
        # 获取 PCD 路径和来源信息
        pcd_path, source_type, message = get_pcd_path_for_map(map_name)
        
        # 检查文件有效性
        is_valid, error_msg = check_pcd_file_valid(pcd_path, map_name) if pcd_path else (False, "文件不存在")
        
        result = {
            'success': True,
            'map_name': map_name,
            'pcd_path': pcd_path,
            'pcd_filename': os.path.basename(pcd_path) if pcd_path else None,
            'source_type': source_type,
            'source_message': message,
            'is_valid': is_valid,
            'recommendation': ''
        }
        
        if pcd_path and os.path.exists(pcd_path):
            result['size_mb'] = round(os.path.getsize(pcd_path) / (1024 * 1024), 2)
            import datetime
            result['modified'] = datetime.datetime.fromtimestamp(
                os.path.getmtime(pcd_path)
            ).strftime('%Y-%m-%d %H:%M')
            
            # 生成建议
            if source_type == 'default':
                result['recommendation'] = (
                    f'⚠️ 当前使用默认 map.pcd，建议为 [{map_name}] 创建专用 PCD 文件\n'
                    f'   可通过建图时保存点云自动生成 {map_name}.pcd'
                )
            elif source_type == 'specific':
                result['recommendation'] = f'✅ [{map_name}] 有专用的 PCD 文件，配置正确'
            
            if is_valid:
                result['status'] = '✅ PCD 文件有效'
            else:
                result['status'] = f'❌ PCD 文件无效: {error_msg}'
                result['recommendation'] += f'\n   错误: {error_msg}'
        else:
            result['status'] = '❌ PCD 文件不存在'
            result['recommendation'] = (
                f'❌ 未找到 [{map_name}] 的 PCD 文件！\n'
                f'   请执行以下操作之一：\n'
                f'   1. 使用该地图重新建图并保存点云\n'
                f'   2. 手动复制其他 PCD 文件为 {map_name}.pcd'
            )
        
        return jsonify(result)
    
    except Exception as e:
        return jsonify({
            'success': False,
            'error': str(e),
            'message': f'❌ 检查 PCD 失败: {str(e)}'
        }), 500


@app.route('/api/relocate', methods=['POST'])
def relocate():
    """FastLIO 智能重定位机器人位置（针对 FastLIO SLAM 优化）"""
    try:
        data = request.get_json() or {}
        x = float(data.get('x', 0.0))
        y = float(data.get('y', 0.0))
        z = float(data.get('z', 0.0))
        roll = float(data.get('roll', 0.0))
        pitch = float(data.get('pitch', 0.0))
        yaw = float(data.get('yaw', 0.0))

        if not navigation_running:
            return jsonify({'success': False, 'message': '请先启动导航'}), 400

        g1nav_dir = os.path.expanduser('~/tang/WK/G1Nav2D')
        
        # 🎯 动态选择 PCD 文件（根据当前选择的地图）
        pcd_path, pcd_source_type, pcd_message = get_pcd_path_for_map(selected_map)

        print(f"\n[RELOCATE] 🗺️  当前地图: {selected_map or '未选择'}")
        print(f"[RELOCATE] 📦 PCD 文件: {os.path.basename(pcd_path) if pcd_path else '无'}")
        print(f"[RELOCATE] 💡 PCD 来源: {pcd_message}")
        
        # 检查 PCD 文件有效性
        if pcd_path:
            is_valid, error_msg = check_pcd_file_valid(pcd_path, selected_map)
            if not is_valid:
                fail_msg = (
                    f'❌ PCD 文件无效\n'
                    f'━━━━━━━━━━━━━━━━━━━━━━━\n'
                    f'📄 文件: {os.path.basename(pcd_path)}\n'
                    f'❌ 错误: {error_msg}\n'
                    f'━━━━━━━━━━━━━━━━━━━━━━━\n'
                    f'💡 解决方案:\n'
                    f'1. 重新建图并保存点云地图\n'
                    f'2. 或复制正确的 PCD 文件到:\n'
                    f'   {PCD_DIR}/{selected_map or "map"}.pcd'
                )
                print(f"[RELOCATE] {fail_msg}")
                socketio.emit('relocate_status', {
                    'status': 'failed',
                    'message': fail_msg
                })
                return jsonify({'success': False, 'message': fail_msg}), 500
        else:
            fail_msg = (
                f'❌ 未找到 PCD 点云文件\n'
                f'━━━━━━━━━━━━━━━━━━━━━━━\n'
                f'💡 请先执行建图操作保存 PCD 地图！'
            )
            print(f"[RELOCATE] {fail_msg}")
            socketio.emit('relocate_status', {
                'status': 'failed',
                'message': fail_msg
            })
            return jsonify({'success': False, 'message': fail_msg}), 500

        env = os.environ.copy()
        env['DISPLAY'] = VNC_DISPLAY
        env['ROS_MASTER_URI'] = 'http://localhost:11311'

        import re

        print("\n" + "="*60)
        print("[RELOCATE] 🚀 FastLIO 重定位开始")
        print("="*60)
        socketio.emit('relocate_status', {'status': 'progress', 'message': '🔍 正在检查 FastLIO 服务...'})

        def check_fastlio_service():
            """检查 FastLIO /slam_reloc 服务是否可用"""
            try:
                result = subprocess.run(
                    ['bash', '-c',
                     f"source {g1nav_dir}/devel/setup.bash && "
                     "timeout 3 rosservice list | grep -E 'slam_reloc|fastlio'"],
                    cwd=g1nav_dir,
                    env=env,
                    capture_output=True,
                    text=True,
                    timeout=5
                )
                if result.returncode == 0 and result.stdout:
                    print(f"[RELOCATE] ✅ 找到服务: {result.stdout.strip()}")
                    return True
                else:
                    print(f"[RELOCATE] ⚠️ 未找到 slam_reloc 服务")
                    return False
            except Exception as e:
                print(f"[RELOCATE] ❌ 检查服务异常: {e}")
                return False

        def check_network_quality():
            """简单网络质量检查"""
            try:
                ping_result = subprocess.run(
                    ['ping', '-c', '1', '-W', '2', 'localhost'],
                    capture_output=True,
                    text=True,
                    timeout=3
                )
                if ping_result.returncode == 0:
                    print("[RELOCATE] ✅ 网络连接正常")
                    return True
                else:
                    print("[RELOCATE] ⚠️ 网络可能不稳定")
                    return False
            except:
                return True

        def get_map_origin():
            """根据当前选择的地图获取原点（始终从文件读取最新值，避免缓存过期）"""
            global selected_map, MAP_ORIGINS

            if selected_map:
                try:
                    yaml_path = f'/home/unitree/tang/map/{selected_map}.yaml'
                    with open(yaml_path, 'r') as f:
                        content = f.read()
                    match = re.search(r'origin:\s*\[([-\d.]+),\s*([-\d.]+)', content)
                    if match:
                        origin_x = float(match.group(1))
                        origin_y = float(match.group(2))

                        MAP_ORIGINS[selected_map] = {
                            'x': origin_x,
                            'y': origin_y,
                            'desc': f'{selected_map} (实时读取)',
                            'source': yaml_path
                        }

                        print(f"[RELOCATE] 📍 地图 [{selected_map}] 原点（实时读取）: ({origin_x:.3f}, {origin_y:.3f})")
                        return origin_x, origin_y
                    else:
                        print(f"[RELOCATE] ⚠️ 无法从 {yaml_path} 解析原点")
                        return None, None
                except Exception as e:
                    print(f"[RELOCATE] ⚠️ 读取 {selected_map}.yaml 失败: {e}")
                    if selected_map in MAP_ORIGINS:
                        print(f"[RELOCATE] ⚠️ 回退到缓存值: {MAP_ORIGINS[selected_map]}")
                        return MAP_ORIGINS[selected_map]['x'], MAP_ORIGINS[selected_map]['y']
                    return None, None
            else:
                print("[RELOCATE] ⚠️ 未选择任何地图，尝试读取默认 mymap.yaml")
                try:
                    with open('/home/unitree/tang/map/mymap.yaml', 'r') as f:
                        content = f.read()
                    match = re.search(r'origin:\s*\[([-\d.]+),\s*([-\d.]+)', content)
                    if match:
                        origin_x = float(match.group(1))
                        origin_y = float(match.group(2))
                        print(f"[RELOCATE] 📍 默认地图原点: ({origin_x:.3f}, {origin_y:.3f})")
                        return origin_x, origin_y
                    return None, None
                except Exception as e:
                    print(f"[RELOCATE] ⚠️ 读取默认地图原点失败: {e}")
                    return None, None

        def execute_fastlio_relocate(init_x, init_y, init_z, init_roll, init_pitch, init_yaw):
            """
            执行 FastLIO 重定位命令
            严格照搬 README.md#L274-279 中 VNC 验证成功的命令：
              rosservice call /slam_reloc "{pcd_path: '.../map.pcd', x: 0.0, y: 0.0, ...}"
            关键：不加 timeout，让 ICP 配准完整跑完（与 VNC 一致）
            返回: (成功与否, 标准输出, 标准错误)
            """
            # 完全照搬 VNC 命令：只 source + rosservice call（无 timeout）
            cmd = (
                f"source {g1nav_dir}/devel/setup.bash && "
                f"rosservice call /slam_reloc "
                f'"{{pcd_path: \'{pcd_path}\', '
                f'x: {init_x}, y: {init_y}, z: {init_z}, '
                f'roll: {init_roll}, pitch: {init_pitch}, yaw: {init_yaw}}}"'
            )

            try:
                result = subprocess.run(
                    ['bash', '-c', cmd],
                    cwd=g1nav_dir,
                    env=env,
                    capture_output=True,
                    text=True,
                    timeout=120  # 给 ICP 配准足够时间（不限制 rosservice 本身）
                )

                stdout = (result.stdout or '').strip()
                stderr = (result.stderr or '').strip()

                is_success = result.returncode == 0 and 'RELOCALIZE CALLED' in stdout

                return is_success, stdout, stderr

            except subprocess.TimeoutExpired:
                print("[RELOCATE] ⏰ 命令执行超时（120秒）- ICP 配准未在限定时间内完成")
                return False, '', 'Timeout'
            except Exception as e:
                print(f"[RELOCATE] ❌ 执行异常: {e}")
                return False, '', str(e)

        def verify_position_updated():
            """
            验证重定位是否真正生效
            简化逻辑：轮询 ICP 状态直到成功或超时
            """
            try:
                # 轮询等待 ICP 完成（最多 90 秒）
                for i in range(18):  # 18 * 5s = 90s
                    time.sleep(5)
                    check_cmd = (
                        f"source {g1nav_dir}/devel/setup.bash && "
                        "timeout 3 rosservice call /slam_reloc_check '{}' 2>&1"
                    )
                    check_result = subprocess.run(
                        ['bash', '-c', check_cmd],
                        cwd=g1nav_dir, env=env,
                        capture_output=True, text=True, timeout=5
                    )
                    if check_result.stdout and 'status: 1' in check_result.stdout:
                        print(f"[RELOCATE] ✅ ICP 配准成功（第 {i+1} 次查询，{5*(i+1)}s）")
                        # 获取 TF 位置
                        tf_cmd = (
                            f"source {g1nav_dir}/devel/setup.bash && "
                            "timeout 3 rosrun tf tf_echo map base_link 2>&1"
                        )
                        tf_result = subprocess.run(
                            ['bash', '-c', tf_cmd],
                            cwd=g1nav_dir, env=env,
                            capture_output=True, text=True, timeout=5
                        )
                        if tf_result.stdout and 'Translation' in tf_result.stdout:
                            m = re.search(
                                r'Translation:\s*\[([-\d.]+),\s*([-\d.]+),',
                                tf_result.stdout
                            )
                            if m:
                                return True, (float(m.group(1)), float(m.group(2)))
                        return True, (0, 0)

                print(f"[RELOCATE] ❌ ICP 配准超时或失败")
                return False, (0, 0)
            except Exception as e:
                print(f"[RELOCATE] 验证异常: {e}")
                return False, (0, 0)

        if not check_fastlio_service():
            msg = ('❌ FastLIO 服务不可用\n'
                   '可能原因：\n'
                   '1. 导航未完全启动\n'
                   '2. FastLIO 节点崩溃\n'
                   '3. ROS Master 连接问题')
            print(f"[RELOCATE] {msg}")
            socketio.emit('relocate_status', {'status': 'failed', 'message': msg})
            return jsonify({'success': False, 'message': msg}), 500

        # 🎯 严格按 README.md#L274-279 执行：map.pcd + (0, 0, 0, 0, 0, 0)
        # 点击即发送命令（不轮询、不等待、不验证）
        # ICP 会在 localizer_node 主循环里异步跑完，RViz 自动更新
        print(f"\n[RELOCATE] 🚀 发送重定位命令（VNC 验证命令）")
        socketio.emit('relocate_status', {'status': 'progress', 'message': '🚀 发送重定位命令...'})

        cmd_ok, out, err = execute_fastlio_relocate(0, 0, 0, 0, 0, 0)

        print(f"[RELOCATE] 命令执行: {'✅ 成功' if cmd_ok else '❌ 失败'}")
        if out:
            print(f"[RELOCATE] 输出: {out[:120]}")
        if err:
            print(f"[RELOCATE] 错误: {err[:120]}")

        if cmd_ok:
            msg = (
                f'✅ 重定位命令已发送！\n'
                f'━━━━━━━━━━━━━━━━━━━━━━━━━━\n'
                f'📦 点云地图: {os.path.basename(pcd_path) if pcd_path else "未知"}\n'
                f'🎯 初始位姿: (0, 0, 0, 0, 0, 0)\n'
                f'⏳ ICP 配准在后台异步进行中\n'
                f'🖥️  请在 noVNC 的 RViz 中查看定位结果\n'
                f'━━━━━━━━━━━━━━━━━━━━━━━━━━'
            )
            print(f"[RELOCATE] {msg}")
            socketio.emit('relocate_status', {'status': 'success', 'message': msg})
            return jsonify({
                'success': True,
                'message': msg,
                'position': {'x': 0, 'y': 0},
                'strategy': 'VNC 命令直接发送'
            })
        else:
            fail_msg = f'❌ 命令执行失败: {err or "未知错误"}'
            print(f"[RELOCATE] {fail_msg}")
            socketio.emit('relocate_status', {'status': 'failed', 'message': fail_msg})
            return jsonify({'success': False, 'message': fail_msg}), 500

    except subprocess.TimeoutExpired:
        timeout_msg = '⏰ 操作超时（网络延迟过高）'
        print(f"[RELOCATE] {timeout_msg}")
        socketio.emit('relocate_status', {'status': 'failed', 'message': timeout_msg})
        return jsonify({'success': False, 'message': timeout_msg}), 500

    except Exception as e:
        err_msg = f'💥 重定位异常: {str(e)}'
        print(f"[RELOCATE] {err_msg}")
        import traceback
        traceback.print_exc()
        socketio.emit('relocate_status', {'status': 'failed', 'message': err_msg})
        return jsonify({'success': False, 'message': err_msg}), 500

def _rviz_capture_loop():
    pass

@app.route('/rviz_stream')
def rviz_stream():
    return Response(status=404)

@app.route('/rviz_snapshot')
def rviz_snapshot():
    return Response(status=404)

@app.route('/api/toggle_rviz', methods=['POST'])
def toggle_rviz():
    """切换RViz显示状态 - 使用VNC+noVNC方案"""
    global rviz_streaming, rviz_process, vnc_process, websockify_process
    
    if rviz_streaming:
        subprocess.run(['pkill', '-f', 'rviz'], capture_output=True)
        subprocess.run(['pkill', '-f', 'roslaunch'], capture_output=True)
        subprocess.run(['pkill', '-f', 'roscore'], capture_output=True)
        subprocess.run(['pkill', '-f', 'rosout'], capture_output=True)
        _stop_vnc()
        rviz_process = None
        rviz_streaming = False
        socketio.emit('rviz_status', {
            'status': 'stopped',
            'message': 'RViz已停止'
        })
        return jsonify({'success': True, 'message': 'RViz已停止'})
    else:
        try:
            vnc_result = subprocess.run(
                ['vncserver', VNC_DISPLAY, '-geometry', '1920x1080', '-depth', '24',
                 '-xstartup', '/usr/bin/xterm', '-localhost', 'no'],
                capture_output=True, text=True, timeout=10
            )
            if vnc_result.returncode != 0:
                if f"already running" not in vnc_result.stderr and f"already running" not in vnc_result.stdout:
                    return jsonify({'success': False, 'message': f'VNC启动失败: {vnc_result.stderr}'}), 500
            time.sleep(2)
            
            websockify_process = subprocess.Popen(
                ['websockify', '--web', NOVNC_PATH, str(WEBSOCKIFY_PORT), f'localhost:{VNC_PORT}'],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.PIPE
            )
            time.sleep(1)
            
            if websockify_process.poll() is not None:
                _, ws_err = websockify_process.communicate()
                return jsonify({'success': False, 'message': f'websockify启动失败: {ws_err.decode()}'}), 500
            
            env = os.environ.copy()
            env['DISPLAY'] = VNC_DISPLAY
            g1nav_dir = os.path.expanduser('~/tang/WK/G1Nav2D')
            env['ROS_PACKAGE_PATH'] = f"{g1nav_dir}/devel:{env.get('ROS_PACKAGE_PATH', '')}"
            
            rviz_process = subprocess.Popen(
                ['bash', '-c', f'source {g1nav_dir}/devel/setup.bash && roslaunch fastlio navigation.launch'],
                cwd=g1nav_dir,
                env=env,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE
            )
            print("正在启动导航（包含RViz）...")
            time.sleep(10)
            
            result = rviz_process.poll()
            if result is not None:
                stdout, stderr = rviz_process.communicate()
                error_msg = f"导航启动失败，返回码: {result}\nSTDERR: {stderr.decode()}"
                print(error_msg)
                _stop_vnc()
                return jsonify({'success': False, 'message': error_msg}), 500
            
            rviz_streaming = True
            socketio.emit('rviz_status', {
                'status': 'started',
                'message': 'RViz已启动（可交互）'
            })
            return jsonify({'success': True, 'message': 'RViz已启动（可交互）'})
            
        except Exception as e:
            error_msg = f'启动RViz失败：{str(e)}'
            print(error_msg)
            _stop_vnc()
            return jsonify({'success': False, 'message': error_msg}), 500


@app.route('/api/execute', methods=['POST'])
def execute_action_api():
    """执行动作API"""
    global current_action
    
    if not initialized:
        return jsonify({'success': False, 'message': 'SDK未初始化'}), 400
    
    data = request.get_json() or {}
    action_id = data.get('action_id')
    
    if action_id is None:
        return jsonify({'success': False, 'message': '缺少action_id参数'}), 400
    
    # 查找动作
    action = None
    for a in action_list:
        if a['id'] == action_id:
            action = a
            break
    
    if not action:
        return jsonify({'success': False, 'message': f'未知的动作ID: {action_id}'}), 400
    
    with action_lock:
        if current_action is not None:
            return jsonify({'success': False, 'message': '有动作正在执行中'}), 400
        
        current_action = action_id
    
    try:
        # 执行动作
        success = execute_action(action_id)
        
        with action_lock:
            current_action = None
        
        if success:
            socketio.emit('action_complete', {
                'action_id': action_id,
                'action_name': action['name'],
                'success': True
            })
            return jsonify({
                'success': True,
                'message': f'动作 "{action["name"]}" 执行成功',
                'action_id': action_id,
                'action_name': action['name']
            })
        else:
            return jsonify({
                'success': False,
                'message': f'动作 "{action["name"]}" 执行失败',
                'action_id': action_id
            }), 500
            
    except Exception as e:
        with action_lock:
            current_action = None
        return jsonify({'success': False, 'message': f'执行动作失败: {str(e)}'}), 500

# 动作名称到ID的映射
action_name_map = {
    0: "release arm",
    1: "shake hand",
    2: "high five",
    3: "hug",
    4: "high wave",
    5: "clap",
    6: "face wave",
    7: "left kiss",
    8: "heart",
    9: "right heart",
    10: "hands up",
    11: "x-ray",
    12: "right hand up",
    13: "reject",
    14: "right kiss",
    15: "two-hand kiss"
}

def execute_action(action_id):
    """执行具体的机械臂动作"""
    global arm_client
    
    try:
        action_name = action_name_map.get(action_id)
        if not action_name:
            print(f"未知的动作ID: {action_id}")
            return False
        
        # 使用action_map获取动作值并执行
        action_value = action_map.get(action_name)
        if action_value is not None:
            arm_client.ExecuteAction(action_value)
            time.sleep(2.0)
            return True
        else:
            print(f"动作 {action_name} 未在action_map中找到")
            return False
    except Exception as e:
        print(f"动作执行失败: {e}")
        return False



# ==================== 小智智能体配置代理 ====================
# APP 不直接调 xiaozhi.me，由这里转发。token 存本地 xiaozhi_auth.json。
import xiaozhi_proxy

def _agent_result(ok, data, status):
    """统一包装 xiaozhi_proxy 的返回为 Flask 响应。"""
    code = status if status and status >= 200 else 200
    if ok:
        return jsonify({"success": True, "data": data}), code
    # data 是错误消息或错误体
    if isinstance(data, dict):
        return jsonify({"success": False, **data}), code
    return jsonify({"success": False, "message": data}), code


@app.route('/api/agent/save_token', methods=['POST'])
def agent_save_token():
    """用户手动粘贴 token 后保存。body: {token}。"""
    body = request.get_json() or {}
    token = body.get("token")
    if not token:
        return jsonify({"success": False, "message": "缺少 token"}), 400
    ok, msg = xiaozhi_proxy.save_token(token)
    return jsonify({"success": ok, "message": msg})


@app.route('/api/agent/auth_status', methods=['GET'])
def agent_auth_status():
    """检查本地 token 是否有效。"""
    ok, data, status = xiaozhi_proxy.auth_status()
    return _agent_result(ok, data, status)


@app.route('/api/agent/logout', methods=['POST'])
def agent_logout():
    """退出登录，清本地 token。"""
    ok, data, status = xiaozhi_proxy.logout()
    return _agent_result(ok, data, status)


@app.route('/api/agent/select', methods=['POST'])
def agent_select():
    """切换当前 agent_id。body: {agent_id}。"""
    body = request.get_json() or {}
    aid = body.get("agent_id")
    if not aid:
        return jsonify({"success": False, "message": "缺少 agent_id"}), 400
    xiaozhi_proxy.set_agent_id(str(aid))
    return jsonify({"success": True, "agent_id": xiaozhi_proxy.get_agent_id()}), 200


@app.route('/api/agent/list', methods=['GET'])
def agent_list():
    """列智能体。"""
    ok, data, status = xiaozhi_proxy.list_agents()
    return _agent_result(ok, data, status)


@app.route('/api/agent/config', methods=['GET'])
def agent_get_config():
    """读当前智能体配置。"""
    ok, data, status = xiaozhi_proxy.get_config()
    return _agent_result(ok, data, status)


@app.route('/api/agent/config', methods=['POST'])
def agent_save_config():
    """保存智能体配置。body: 配置 dict。"""
    body = request.get_json() or {}
    if not isinstance(body, dict) or not body:
        return jsonify({"success": False, "message": "请求体为空"}), 400
    ok, data, status = xiaozhi_proxy.save_config(body)
    return _agent_result(ok, data, status)


@app.route('/api/agent/voices', methods=['GET'])
def agent_voices():
    """音色列表。"""
    ok, data, status = xiaozhi_proxy.list_voices()
    return _agent_result(ok, data, status)


@app.route('/api/agent/models', methods=['GET'])
def agent_models():
    """LLM 模型列表（动态拉取，跟控制台一致）。"""
    ok, data, status = xiaozhi_proxy.list_models()
    return _agent_result(ok, data, status)


@app.route('/api/agent/tts_list', methods=['GET'])
def agent_tts_list():
    """音色 + 语言列表（音色按语言分组，跟控制台一致）。"""
    ok, data, status = xiaozhi_proxy.get_tts_list()
    return _agent_result(ok, data, status)


@app.route('/api/agent/templates', methods=['GET'])
def agent_templates():
    """角色模板列表（套用预设角色）。"""
    ok, data, status = xiaozhi_proxy.list_templates()
    return _agent_result(ok, data, status)


@app.route('/api/agent/mcp_tools', methods=['GET'])
def agent_mcp_tools():
    """MCP 端点列表（可选项）。"""
    ok, data, status = xiaozhi_proxy.list_mcp_tools()
    return _agent_result(ok, data, status)


@app.route('/api/agent/knowledge_bases', methods=['GET'])
def agent_knowledge_bases():
    """知识库列表（可选项）。"""
    ok, data, status = xiaozhi_proxy.list_knowledge_bases()
    return _agent_result(ok, data, status)


# ==================== 知识库管理（CRUD）====================
@app.route('/api/agent/kb/list', methods=['GET'])
def agent_kb_list():
    """知识库分页列表。?page=&pageSize="""
    page = int(request.args.get("page", 1))
    page_size = int(request.args.get("pageSize", 10))
    ok, data, status = xiaozhi_proxy.list_knowledge_bases_page(page, page_size)
    return _agent_result(ok, data, status)


@app.route('/api/agent/kb/create', methods=['POST'])
def agent_kb_create():
    """创建知识库。body: {name, description}"""
    body = request.get_json() or {}
    name = body.get("name")
    if not name:
        return jsonify({"success": False, "message": "缺少 name"}), 400
    desc = body.get("description", "")
    ok, data, status = xiaozhi_proxy.create_knowledge_base(name, desc)
    return _agent_result(ok, data, status)


@app.route('/api/agent/kb/update', methods=['POST'])
def agent_kb_update():
    """改知识库。body: {id, name, description}"""
    body = request.get_json() or {}
    kb_id = body.get("id")
    name = body.get("name")
    if not kb_id or not name:
        return jsonify({"success": False, "message": "缺少 id 或 name"}), 400
    desc = body.get("description", "")
    ok, data, status = xiaozhi_proxy.update_knowledge_base(kb_id, name, desc)
    return _agent_result(ok, data, status)


@app.route('/api/agent/kb/delete', methods=['GET'])
def agent_kb_delete():
    print("!!! DELETE ROUTE ENTERED, args=", dict(request.args), "data=", request.data, "content_type=", request.content_type, flush=True)
    """删知识库。?id=X

    用 GET + query param，避免 Werkzeug 2.3 对 application/json 空 body 的 400。
    """
    kb_id = request.args.get("id")
    if not kb_id:
        return jsonify({"success": False, "message": "缺少 id"}), 400
    ok, data, status = xiaozhi_proxy.delete_knowledge_base(kb_id)
    return _agent_result(ok, data, status)


# ==================== 知识库文档/切片管理 ====================
@app.route('/api/agent/kb/documents', methods=['GET'])
def agent_kb_documents():
    """文档列表。?kbId=&page=&pageSize="""
    kb_id = request.args.get("kbId")
    if not kb_id:
        return jsonify({"success": False, "message": "缺少 kbId"}), 400
    page = int(request.args.get("page", 1))
    page_size = int(request.args.get("pageSize", 10))
    ok, data, status = xiaozhi_proxy.list_documents(kb_id, page, page_size)
    return _agent_result(ok, data, status)


@app.route('/api/agent/kb/document/chunks', methods=['GET'])
def agent_kb_doc_chunks():
    """文档切片。?documentId=&page=&pageSize="""
    document_id = request.args.get("documentId")
    if not document_id:
        return jsonify({"success": False, "message": "缺少 documentId"}), 400
    page = int(request.args.get("page", 1))
    page_size = int(request.args.get("pageSize", 50))
    ok, data, status = xiaozhi_proxy.list_chunks(document_id, page, page_size)
    return _agent_result(ok, data, status)


@app.route('/api/agent/kb/document/upload', methods=['POST'])
def agent_kb_doc_upload():
    """上传文件拿 file_md5。multipart 字段名 file。"""
    fs = request.files.get("file")
    if not fs:
        return jsonify({"success": False, "message": "缺少 file"}), 400
    filename = fs.filename or "upload.txt"
    file_bytes = fs.read()
    ok, data, status = xiaozhi_proxy.upload_document_file(file_bytes, filename)
    return _agent_result(ok, data, status)


@app.route('/api/agent/kb/document/create', methods=['POST'])
def agent_kb_doc_create():
    """用已上传文件的 md5 建文档。body: {kbId, fileMd5}"""
    body = request.get_json() or {}
    kb_id = body.get("kbId")
    file_md5 = body.get("fileMd5")
    if not kb_id or not file_md5:
        return jsonify({"success": False, "message": "缺少 kbId 或 fileMd5"}), 400
    ok, data, status = xiaozhi_proxy.create_document(kb_id, file_md5)
    return _agent_result(ok, data, status)


@app.route('/api/agent/kb/document/delete', methods=['GET'])
def agent_kb_doc_delete():
    """删文档。?kbId=&documentId=

    用 GET + query param，避免 Werkzeug 2.3 对 application/json 空 body 的 400。
    """
    kb_id = request.args.get("kbId")
    document_id = request.args.get("documentId")
    if not kb_id or not document_id:
        return jsonify({"success": False, "message": "缺少 kbId 或 documentId"}), 400
    ok, data, status = xiaozhi_proxy.delete_document(kb_id, document_id)
    return _agent_result(ok, data, status)


@app.route('/api/agent/optimize_character', methods=['POST'])
def agent_optimize_character():
    """AI 优化人设。body: {character}。"""
    body = request.get_json() or {}
    char = body.get("character")
    if not char:
        return jsonify({"success": False, "message": "缺少 character"}), 400
    ok, data, status = xiaozhi_proxy.optimize_character(char)
    return _agent_result(ok, data, status)


@app.route('/api/agent/apply', methods=['POST'])
def agent_apply():
    """保存配置后重启小野 AI 让新配置生效。"""
    try:
        if xiaoye_running:
            stop_xiaoye()
            time.sleep(3)
        start_xiaoye()
        return jsonify({"success": True, "message": "小野 AI 已重启，新配置将在下次会话生效"})
    except Exception as e:
        return jsonify({"success": False, "message": f"重启失败: {e}"}), 500


@socketio.on('connect')
def handle_connect():
    """处理客户端连接"""
    global virtual_remote_connected_clients
    virtual_remote_connected_clients += 1
    print(f'客户端已连接 (虚拟遥控器连接数: {virtual_remote_connected_clients})')
    emit('connected', {'message': '连接成功'})
    # 同步虚拟遥控器状态
    emit('virtual_remote_status', virtual_remote_publisher.get_status())

@socketio.on('disconnect')
def handle_disconnect():
    """处理客户端断开"""
    global virtual_remote_connected_clients
    virtual_remote_connected_clients = max(0, virtual_remote_connected_clients - 1)
    print(f'客户端已断开 (虚拟遥控器连接数: {virtual_remote_connected_clients})')
    if virtual_remote_connected_clients == 0:
        virtual_remote_publisher.state.reset()
        print("[VirtualRemote] 无客户端连接，已重置遥控器状态")

@socketio.on('execute_action')
def handle_execute_action(data):
    """处理WebSocket动作执行请求"""
    global current_action
    
    if not initialized:
        emit('action_status', {
            'action_id': data.get('action_id'),
            'status': 'error',
            'message': 'SDK未初始化'
        })
        return
    
    action_id = data.get('action_id')
    if action_id is None:
        emit('action_status', {
            'action_id': action_id,
            'status': 'error',
            'message': '缺少action_id参数'
        })
        return
    
    # 查找动作
    action = None
    for a in action_list:
        if a['id'] == action_id:
            action = a
            break
    
    if not action:
        emit('action_status', {
            'action_id': action_id,
            'status': 'error',
            'message': f'未知的动作ID: {action_id}'
        })
        return
    
    with action_lock:
        if current_action is not None:
            emit('action_status', {
                'action_id': action_id,
                'status': 'error',
                'message': '有动作正在执行中'
            })
            return
        
        current_action = action_id
    
    try:
        # 发送执行中状态
        emit('action_status', {
            'action_id': action_id,
            'action_name': action['name'],
            'status': 'executing',
            'message': f'正在执行动作: {action["name"]}'
        })
        
        # 执行动作
        success = execute_action(action_id)
        
        with action_lock:
            current_action = None
        
        if success:
            emit('action_status', {
                'action_id': action_id,
                'action_name': action['name'],
                'status': 'completed',
                'message': f'动作 "{action["name"]}" 执行成功'
            })
        else:
            emit('action_status', {
                'action_id': action_id,
                'action_name': action['name'],
                'status': 'error',
                'message': f'动作 "{action["name"]}" 执行失败'
            })
            
    except Exception as e:
        with action_lock:
            current_action = None
        emit('action_status', {
            'action_id': action_id,
            'action_name': action.get('name', '未知'),
            'status': 'error',
            'message': f'执行动作失败: {str(e)}'
        })


# ============ 虚拟遥控器 WebSocket 事件 ============
@socketio.on('virtual_remote_init')
def on_virtual_remote_init(data):
    """初始化虚拟遥控器（独立于init_clients，默认eth0）"""
    print(f"[VirtualRemote] 收到 virtual_remote_init 请求, data={data}, 已初始化={virtual_remote_publisher.initialized}")
    if not virtual_remote_publisher.initialized:
        iface = 'eth0'
        if data and isinstance(data, dict):
            iface = data.get('interface', 'eth0')
        success, message = virtual_remote_publisher.init_dds(iface)
        print(f"[VirtualRemote] init_dds 结果: success={success}, message={message}, running={virtual_remote_publisher.running}")
        emit('virtual_remote_init_result', {
            'success': success,
            'message': message,
            'running': virtual_remote_publisher.running
        })
    else:
        print(f"[VirtualRemote] 已初始化，返回就绪状态, running={virtual_remote_publisher.running}")
        emit('virtual_remote_init_result', {
            'success': True,
            'message': '虚拟遥控器已就绪',
            'running': virtual_remote_publisher.running
        })

@socketio.on('virtual_remote_joystick')
def on_virtual_remote_joystick(data):
    """接收摇杆数据"""
    stick = data.get('stick')
    x = float(data.get('x', 0))
    y = float(data.get('y', 0))
    virtual_remote_publisher.state.set_joystick(stick, x, y)

@socketio.on('virtual_remote_button_down')
def on_virtual_remote_button_down(data):
    name = data.get('name')
    print(f"[VirtualRemote] 按键按下: {name}")
    virtual_remote_publisher.state.set_button(name, True)

@socketio.on('virtual_remote_button_up')
def on_virtual_remote_button_up(data):
    name = data.get('name')
    print(f"[VirtualRemote] 按键释放: {name}")
    virtual_remote_publisher.state.set_button(name, False)

@socketio.on('virtual_remote_emergency_stop')
def on_virtual_remote_emergency_stop():
    print("[VirtualRemote] 紧急停止!")
    virtual_remote_publisher.state.reset()
    emit('virtual_remote_emergency_ack', {'stopped': True}, broadcast=True)

@socketio.on('virtual_remote_reset')
def on_virtual_remote_reset():
    virtual_remote_publisher.state.reset()
    emit('virtual_remote_status', virtual_remote_publisher.get_status())


# ============ 键盘控制 WebSocket 事件 ============

@socketio.on('keyboard_enable')
def on_keyboard_enable():
    """启用键盘控制"""
    success, message = keyboard_controller.enable()
    emit('keyboard_result', {'success': success, 'message': message})
    if success:
        emit('keyboard_status', keyboard_controller.get_status())

@socketio.on('keyboard_disable')
def on_keyboard_disable():
    """禁用键盘控制"""
    success, message = keyboard_controller.disable()
    emit('keyboard_result', {'success': success, 'message': message})
    emit('keyboard_status', keyboard_controller.get_status())

@socketio.on('keydown')
def on_keydown(data):
    """按键按下"""
    key = data.get('key', '')
    result, message = keyboard_controller.process_key(key)
    emit('keydown_result', {'key': key, 'result': result, 'message': message})
    if result:
        emit('keyboard_status', keyboard_controller.get_status())

@socketio.on('keyup')
def on_keyup(data):
    """按键松开"""
    key = data.get('key', '')
    keyboard_controller.release_key(key)

@socketio.on('keyboard_get_status')
def on_keyboard_get_status():
    """获取键盘控制状态"""
    emit('keyboard_status', keyboard_controller.get_status())


# ============ 语音动作 WebSocket 事件 ============
@socketio.on('voice_action_execute')
def on_voice_action_execute(data):
    """执行语音+动作组合"""
    text = data.get('text', '').strip()
    action_id = data.get('action_id')
    auto_reset = data.get('auto_reset', True)

    emit('voice_action_status', {'status': 'executing', 'message': '正在执行...'})

    # 在后台线程中执行（避免阻塞WebSocket）
    def do_execute():
        try:
            success, result = voice_action_controller.perform_interaction(text, action_id, auto_reset)
            if success:
                emit('voice_action_status', {
                    'status': 'completed',
                    'results': result,
                    'message': '组合执行完成'
                })
            else:
                emit('voice_action_status', {
                    'status': 'error',
                    'message': str(result)
                })
        except Exception as e:
            emit('voice_action_status', {
                'status': 'error',
                'message': f'执行异常: {e}'
            })

    threading.Thread(target=do_execute, daemon=True).start()


@socketio.on('voice_speak_only')
def on_voice_speak_only(data):
    """仅播放语音"""
    text = data.get('text', '').strip()
    if not text:
        emit('voice_action_status', {'status': 'error', 'message': '语音内容为空'})
        return

    def do_speak():
        try:
            success, msg = voice_action_controller.speak(text)
            emit('voice_action_status', {
                'status': 'completed' if success else 'error',
                'step': 'voice',
                'message': msg
            })
        except Exception as e:
            emit('voice_action_status', {'status': 'error', 'message': f'异常: {e}'})

    threading.Thread(target=do_speak, daemon=True).start()


@socketio.on('voice_action_only')
def on_voice_action_only(data):
    """仅执行动作"""
    action_id = data.get('action_id')
    if action_id is None or action_id == -1:
        emit('voice_action_status', {'status': 'error', 'message': '请选择动作'})
        return

    def do_action():
        try:
            success, msg = voice_action_controller.execute_action(action_id)
            emit('voice_action_status', {
                'status': 'completed' if success else 'error',
                'step': 'action',
                'message': msg
            })
        except Exception as e:
            emit('voice_action_status', {'status': 'error', 'message': f'异常: {e}'})

    threading.Thread(target=do_action, daemon=True).start()


@socketio.on('voice_reset_arm')
def on_voice_reset_arm():
    """复位手臂"""
    def do_reset():
        try:
            success, msg = voice_action_controller.reset_arm()
            emit('voice_action_status', {
                'status': 'completed' if success else 'error',
                'step': 'reset',
                'message': msg
            })
        except Exception as e:
            emit('voice_action_status', {'status': 'error', 'message': f'异常: {e}'})

    threading.Thread(target=do_reset, daemon=True).start()

def _wait_for_network_interface(interface, timeout=60):
    """等待网络接口可用（解决开机时 eth0 尚未就绪导致 DDS 初始化失败的问题）"""
    import subprocess as sp
    deadline = time.time() + timeout
    while time.time() < deadline:
        try:
            r = sp.run(['ip', 'link', 'show', interface],
                       capture_output=True, text=True, timeout=5)
            if r.returncode == 0:
                # 接口存在，再确认是否已 UP
                if 'state UP' in r.stdout or 'UP' in r.stdout.split('\n')[0]:
                    return True
                # 接口存在但未 UP，继续等待
        except Exception:
            pass
        time.sleep(1)
    return False


def _init_sdk_with_retry(network_interface, max_attempts=120, interval=5):
    """后台线程：持续重试 SDK 初始化，直到成功。

    解决开机时 systemd 启动服务早于 eth0 就绪导致 ChannelFactoryInitialize
    报 'eth0: does not match an available interface' 的问题。
    Flask 服务器会立即启动（页面可访问），SDK 在 eth0 就绪后自动完成初始化。
    """
    # 先等网络接口就绪
    print(f"[SDK Init] ⏳ 等待网络接口 {network_interface} 就绪...")
    if not _wait_for_network_interface(network_interface, timeout=120):
        print(f"[SDK Init] ⚠️ 网络接口 {network_interface} 等待超时，仍将尝试初始化...")

    for attempt in range(1, max_attempts + 1):
        if initialized:
            return
        print(f"[SDK Init] 第 {attempt}/{max_attempts} 次尝试初始化 SDK...")
        try:
            if init_clients(network_interface):
                print(f"[SDK Init] ✅ 第 {attempt} 次尝试成功，SDK 已就绪")
                return
        except Exception as e:
            print(f"[SDK Init] 第 {attempt} 次异常: {e}")
        if attempt < max_attempts:
            time.sleep(interval)

    print(f"[SDK Init] ❌ 已达最大重试次数 {max_attempts}，SDK 仍未初始化。"
          f"请检查网络接口/机器人状态，或手动调用 /api/init，或重启服务。")


if __name__ == '__main__':
    import sys

    network_interface = 'eth0'
    if len(sys.argv) > 1:
        network_interface = sys.argv[1]

    print(f"🚀 启动Web控制服务器...")
    print(f"📡 网络接口: {network_interface}")
    print(f"🌐 访问地址: http://0.0.0.0:5000")

    # 虚拟遥控器独立初始化（不依赖init_clients，确保始终可用）
    # 失败也没关系，前端连接时会再次触发 virtual_remote_init
    virtual_remote_publisher.init_dds(network_interface)

    # 初始化SDK客户端 —— 后台重试，避免开机时 eth0 未就绪导致服务假死
    # （之前是同步调用一次，失败后 initialized 永远为 False，必须手动 restart 才能恢复）
    sdk_init_thread = threading.Thread(
        target=_init_sdk_with_retry,
        args=(network_interface,),
        daemon=True,
        name='sdk-init-retry'
    )
    sdk_init_thread.start()

    # 启动Flask服务器（不等待SDK初始化完成，页面可立即访问）
    socketio.run(app, host='0.0.0.0', port=5000, debug=False, allow_unsafe_werkzeug=True)
