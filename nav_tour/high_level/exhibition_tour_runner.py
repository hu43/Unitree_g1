#!/usr/bin/env python3
"""Exhibition / patrol tour runner for G1.

Replaces the old one-shot generated navigation script with a persistent,
command-driven state machine (scan-style tour semantics):

  start / pause / resume / skip / stop

Control channel:
  JSON command file  (Flask writes, runner polls)
  JSON status  file  (runner writes, Flask/UI reads)

Safety behaviour:
  - Stop = cancel move_base goal + zero /cmd_vel + LocoClient.StopMove,
    keep the navigation stack alive, allow joystick takeover.
  - Pause keeps the runner alive and can resume from the current waypoint.
  - Localization loss pauses the tour; it auto-resumes when TF is healthy.
  - Blocked / no-progress goals clear costmaps, resend, then skip with voice.
  - Stopping during a dance exits the dance FSM safely before halting.
  - --dry-run drives the whole state machine without any motion/DDS command.
"""
import argparse
import json
import math
import os
import sys
import threading
import time
import traceback

import actionlib
import rospy
import tf
from geometry_msgs.msg import PoseStamped, Twist
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from std_srvs.srv import Empty
from tf.transformations import euler_from_quaternion, quaternion_from_euler

try:
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher
    from unitree_sdk2py.g1.arm.g1_arm_action_client import G1ArmActionClient, action_map
    from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient
    from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
    from unitree_sdk2py.idl.unitree_go.msg.dds_ import WirelessController_

    SDK_AVAILABLE = True
except Exception as _sdk_exc:  # dry-run can still run without the SDK
    SDK_AVAILABLE = False
    print(f"[runner] unitree_sdk2py unavailable: {_sdk_exc}")

VR_KEY_BITS = {
    "R1": 0, "L1": 1, "Start": 2, "Select": 3, "R2": 4, "L2": 5,
    "F1": 6, "F3": 7, "A": 8, "B": 9, "X": 10, "Y": 11,
    "Up": 12, "Right": 13, "Down": 14, "Left": 15,
}

ACTION_NAME_MAP = {
    0: "release arm", 1: "shake hand", 2: "high five", 3: "hug",
    4: "high wave", 5: "clap", 6: "face wave", 7: "left kiss",
    8: "heart", 9: "right heart", 10: "hands up", 11: "x-ray",
    12: "right hand up", 13: "reject", 14: "right kiss", 15: "two-hand kiss",
}

DANCE_KEYS = {
    "kungfu": ["R1", "Select"],
    "dance1": ["R1", "Up"],
    "dance2": ["R1", "Left"],
    "dance3": ["R1", "Right"],
    "mech3": ["R1", "Down"],
    "jkd": ["R2", "Up"],
    "twist": ["R2", "Left"],
    "mech1": ["L1", "X"],
    "mech4": ["L1", "Y"],
    "ballet": ["L1", "A"],
}

CMD_FILE_DEFAULT = "/home/unitree/tang/exhibition_paths/_runtime/cmd.json"
STATUS_FILE_DEFAULT = "/home/unitree/tang/exhibition_paths/_runtime/status.json"


def atomic_write_json(path, payload):
    tmp = path + ".tmp"
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(payload, f, ensure_ascii=False, indent=2)
    os.replace(tmp, path)


def wrap_pi(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class RobotIO:
    """Thin wrapper around the Unitree SDK. No-op in dry-run mode."""

    def __init__(self, network_interface, dry_run=False):
        self.dry_run = dry_run
        self.sdk = False
        self.loco = None
        self.audio = None
        self.arm = None
        self.vr_pub = None
        self._vr_lock = threading.Lock()
        self._vr_keys = 0
        self._vr_stop = False
        if self.dry_run:
            return
        if not SDK_AVAILABLE:
            raise RuntimeError("unitree_sdk2py not available (non-dry run)")
        try:
            ChannelFactoryInitialize(0, network_interface)
            self.loco = LocoClient()
            self.loco.SetTimeout(10.0)
            self.loco.Init()
            self.audio = AudioClient()
            self.audio.Init()
            self.audio.SetTimeout(10.0)
            self._wake_audio()
            self.arm = G1ArmActionClient()
            self.arm.Init()
            self.vr_pub = ChannelPublisher("rt/wirelesscontroller", WirelessController_)
            self.vr_pub.Init()
            self.sdk = True
            threading.Thread(target=self._vr_loop, daemon=True).start()
        except Exception:
            self.close()
            raise

    def _wake_audio(self):
        for _ in range(5):
            try:
                self.audio.GetVolume()
                break
            except Exception:
                time.sleep(1.0)
        try:
            self.audio.SetVolume(100)
        except Exception:
            pass

    def _vr_loop(self):
        while not self._vr_stop and not rospy.is_shutdown():
            try:
                with self._vr_lock:
                    keys = self._vr_keys
                msg = WirelessController_(lx=0.0, ly=0.0, rx=0.0, ry=0.0, keys=keys)
                self.vr_pub.Write(msg)
            except Exception:
                pass
            time.sleep(0.01)

    def press_keys(self, key_names, hold=0.2):
        if not self.sdk:
            return
        bits = 0
        for name in key_names:
            bits |= (1 << VR_KEY_BITS.get(name, 0))
        with self._vr_lock:
            self._vr_keys |= bits
        time.sleep(hold)
        with self._vr_lock:
            self._vr_keys &= ~bits

    def speak(self, text):
        if not text:
            return
        if not self.sdk or self.audio is None:
            return
        try:
            self.audio.TtsMaker(text, 0)
        except Exception as exc:
            print(f"[runner] TTS failed: {exc}")

    def execute_arm(self, action_id):
        if not self.sdk or self.arm is None:
            return
        name = ACTION_NAME_MAP.get(int(action_id))
        if not name:
            return
        try:
            self.arm.ExecuteAction(action_map.get(name))
        except Exception as exc:
            print(f"[runner] arm action failed: {exc}")

    def reset_arm(self):
        if not self.sdk or self.arm is None:
            return
        try:
            self.arm.ExecuteAction(99)
        except Exception as exc:
            print(f"[runner] arm reset failed: {exc}")

    def dance(self, dance_keys, duration, cancel_event):
        """Blocking dance sequence, interruptible via cancel_event."""
        if not self.sdk or self.loco is None or not dance_keys:
            return
        try:
            self.loco.SetFsmId(503)
        except Exception as exc:
            print(f"[runner] dance FSM 503 failed: {exc}")
        time.sleep(1.0)
        if cancel_event.is_set():
            self._dance_exit()
            return
        self.press_keys(dance_keys, hold=0.3)
        end = time.monotonic() + max(0.0, float(duration))
        while time.monotonic() < end and not cancel_event.is_set() and not rospy.is_shutdown():
            time.sleep(0.1)
        self._dance_exit()

    def _dance_exit(self):
        for _ in range(2):
            self.press_keys(["Start"], hold=0.15)
            time.sleep(0.15)
        try:
            self.loco.SetFsmId(501)
        except Exception as exc:
            print(f"[runner] dance FSM 501 failed: {exc}")
        time.sleep(1.0)

    def stop_move(self):
        if not self.sdk or self.loco is None:
            return
        try:
            self.loco.StopMove()
        except Exception as exc:
            print(f"[runner] StopMove failed: {exc}")

    def close(self):
        self._vr_stop = True


class TourRunner:
    def __init__(self, args):
        self.args = args
        self.cmd_file = args.cmd_file
        self.status_file = args.status_file
        self.dry_run = args.dry_run

        self.io = RobotIO(args.network_interface, dry_run=self.dry_run)

        self.listener = tf.TransformListener()
        self.cmd_vel_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=5)
        self.mpc_enable_pub = rospy.Publisher("/mpc_enable", Bool, queue_size=1, latch=True)
        self.clear_costmaps = rospy.ServiceProxy("/move_base/clear_costmaps", Empty)
        self.move_base = None
        if not self.dry_run:
            self.move_base = actionlib.SimpleActionClient("move_base", MoveBaseAction)
            if not self.move_base.wait_for_server(rospy.Duration(15.0)):
                raise RuntimeError("move_base action server not available")
        rospy.Subscriber("/move_base/GlobalPlanner/plan", Path, self._plan_cb)
        rospy.Subscriber("/scan", LaserScan, self._scan_cb)

        self.waypoints = []
        self.idx = -1
        self.state = "waiting"
        self.started = False
        self.stop_requested = False
        self.finished = False
        self.loop_index = 0          # completed full runs
        self.repeat_count = 1        # 1 = once, 0 = infinite
        self.repeat_interval = 10.0
        self.max_speed = 0.0

        self.last_cmd_seq = 0
        self.message = "等待导览命令"
        self.alert = ""

        self.tf_ok = False
        self.tf_last_ok = 0.0
        self.tf_fail_since = 0.0
        self.tf_recover_since = 0.0

        self.goal_sent_time = 0.0
        self.goal_active = False
        self.arrival_distance = 0.25
        self.arrival_yaw = 0.25
        self.turn_start = 0.0
        self.turn_target = 0.0

        self.progress_pos = None
        self.progress_time = 0.0
        self.stuck_count = 0
        self.plan_len = 0
        self.plan_empty_since = 0.0
        self.last_clear_time = 0.0
        self.recover_until = 0.0
        self.recover_reason = ""

        self.stage_thread = None
        self.stage_cancel = threading.Event()
        self.stage_done = threading.Event()
        self.stage_done.set()
        self.skip_after_stage = False
        self.pause_after_stage = False
        self.pause_resume = ""       # travel | advance | interval
        self.interval_start = 0.0

        self.sim_done_time = 0.0
        self.last_status_time = 0.0
        self.last_speak_time = 0.0
        self.last_scan_recover = 0.0
        self.scan_front_min = float("inf")
        self.enable_scan_safety = False

        self.speed_client = None
        self.speed_client_failed = False

        self.create_time = time.monotonic()
        self.exit_after = 0.0

        rospy.on_shutdown(self.on_shutdown)
        self.status("waiting", "等待导览命令")
        self.read_cmd()

    # ---------------- status / command ----------------

    def status(self, state=None, message=None, alert=None):
        if state is not None:
            self.state = state
        if message is not None:
            self.message = message
        if alert is not None:
            self.alert = alert
        wp = self.current_waypoint()
        payload = {
            "seq": self.last_cmd_seq,
            "state": self.state,
            "idx": self.idx,
            "total": len(self.waypoints),
            "loop": self.loop_index,
            "repeat_count": self.repeat_count,
            "repeat_interval": self.repeat_interval,
            "waypoint": wp,
            "distance": self.distance_to_current(),
            "message": self.message,
            "alert": self.alert,
            "dry_run": self.dry_run,
            "pid": os.getpid(),
            "updated_at": time.time(),
        }
        try:
            atomic_write_json(self.status_file, payload)
        except Exception as exc:
            print(f"[runner] status write failed: {exc}")

    def _read_json(self, path):
        try:
            with open(path, "r", encoding="utf-8") as f:
                return json.load(f)
        except Exception:
            return None

    def read_cmd(self):
        data = self._read_json(self.cmd_file)
        if not data:
            return
        seq = int(data.get("seq", 0))
        if seq <= self.last_cmd_seq:
            return
        self.last_cmd_seq = seq
        cmd = data.get("cmd", "")
        if cmd == "start":
            self.handle_start(data)
        elif cmd == "pause":
            self.pause("暂停导览")
        elif cmd == "resume":
            self.resume()
        elif cmd == "skip":
            self.skip()
        elif cmd == "stop":
            self.stop("用户停止导览")
        elif cmd == "set_speed":
            self.set_speed(data.get("max_speed"))
        else:
            print(f"[runner] unknown cmd: {cmd}")

    def handle_start(self, data):
        wps = data.get("waypoints") or []
        if not wps:
            self.status("error", "路径为空，无法开始", alert="路径为空")
            return
        if self.started and self.state not in ("done", "stopped", "error"):
            self.message = "已有导览在执行，忽略重复开始命令"
            return
        opts = data.get("options") or {}
        self.repeat_count = int(opts.get("repeat_count", 1))
        if self.repeat_count < 0:
            self.repeat_count = 1
        self.repeat_interval = float(opts.get("repeat_interval", 10.0))
        self.arrival_distance = float(opts.get("arrival_distance", 0.25))
        self.enable_scan_safety = bool(opts.get("scan_safety", False))
        self.waypoints = wps
        self.idx = 0
        self.loop_index = 0
        self.started = True
        self.stop_requested = False
        self.finished = False
        self.stuck_count = 0
        self.exit_after = 0.0
        self.alert = ""
        self.message = f"导览开始，共 {len(wps)} 站"
        self.stage_cancel.clear()
        self.stage_done.set()
        self.stage_thread = None
        self.plan_empty_since = 0.0
        self.skip_after_stage = False
        self.pause_after_stage = False
        self.pause_resume = ""
        max_speed = opts.get("max_speed")
        if max_speed:
            self.set_speed(max_speed)
        print(f"[runner] start: {len(wps)} waypoints, repeat={self.repeat_count}, "
              f"interval={self.repeat_interval}s, dry_run={self.dry_run}")
        self.speak_async("开始导览")
        self.send_current_goal()

    # ---------------- ROS helpers ----------------

    def _plan_cb(self, msg):
        self.plan_len = len(msg.poses)

    def _scan_cb(self, msg):
        best = float("inf")
        inc = msg.angle_increment or 0.01
        for i, r in enumerate(msg.ranges):
            if not (msg.range_min <= r <= msg.range_max):
                continue
            a = wrap_pi(msg.angle_min + i * inc)
            if -0.45 <= a <= 0.45:
                if r < best:
                    best = r
        self.scan_front_min = best

    def lookup_pose(self):
        trans, rot = self.listener.lookupTransform("/map", "/base_link", rospy.Time(0))
        yaw = euler_from_quaternion(rot)[2]
        return trans[0], trans[1], yaw

    def update_tf_health(self):
        try:
            common = self.listener.getLatestCommonTime("/map", "/base_link")
            age = (rospy.Time.now() - common).to_sec()
            ok = age < 0.5
        except Exception:
            ok = False
        now = time.monotonic()
        if ok:
            if self.tf_fail_since:
                print("[runner] localization recovered")
            self.tf_ok = True
            self.tf_last_ok = now
            self.tf_fail_since = 0.0
            if self.tf_recover_since == 0.0:
                self.tf_recover_since = now
        else:
            self.tf_ok = False
            self.tf_recover_since = 0.0
            if self.tf_fail_since == 0.0:
                self.tf_fail_since = now
                print("[runner] localization lost")

    def distance_to_current(self):
        wp = self.current_waypoint()
        if not wp or not self.tf_ok:
            return None
        try:
            x, y, _ = self.lookup_pose()
            return math.hypot(wp["x"] - x, wp["y"] - y)
        except Exception:
            return None

    def current_waypoint(self):
        if 0 <= self.idx < len(self.waypoints):
            return self.waypoints[self.idx]
        return None

    def set_mpc(self, enabled):
        if self.dry_run:
            return
        try:
            self.mpc_enable_pub.publish(Bool(data=enabled))
        except Exception as exc:
            print(f"[runner] mpc_enable publish failed: {exc}")
        if not enabled:
            self.io.stop_move()

    def set_speed(self, speed):
        if speed is None:
            return
        try:
            v = float(speed)
            if v <= 0:
                return
            if self.speed_client is None and not self.speed_client_failed:
                import dynamic_reconfigure.client
                self.speed_client = dynamic_reconfigure.client.Client(
                    "/move_base/TebLocalPlannerROS", timeout=2.0)
            if self.speed_client is None:
                return
            cfg = {
                "max_vel_x": v,
                "max_vel_theta": max(0.3, min(0.9, v * 1.2)),
            }
            for key, value in cfg.items():
                try:
                    self.speed_client.update_configuration({key: value})
                except Exception as exc:
                    print(f"[runner] TEB param {key} not applied: {exc}")
            self.max_speed = v
            print(f"[runner] TEB speed set to {v} m/s")
        except Exception as exc:
            self.speed_client = None
            self.speed_client_failed = True
            print(f"[runner] TEB dynamic speed failed (continue with yaml): {exc}")

    def _publish_zero(self):
        if self.dry_run:
            return
        for _ in range(10):
            self.cmd_vel_pub.publish(Twist())
            time.sleep(0.02)

    def halt(self, cancel_goal=True, disable_mpc=True):
        if self.dry_run:
            self.goal_active = False
            return
        if cancel_goal and self.move_base is not None:
            try:
                self.move_base.cancel_all_goals()
            except Exception:
                pass
        if disable_mpc:
            self.set_mpc(False)
        self._publish_zero()
        self.io.stop_move()
        self.goal_active = False

    def clear_costmaps_once(self):
        try:
            self.clear_costmaps()
            self.last_clear_time = time.monotonic()
            print("[runner] costmaps cleared")
            return True
        except Exception as exc:
            print(f"[runner] clear_costmaps failed: {exc}")
            return False

    def speak_async(self, text):
        if not text or self.dry_run:
            return
        threading.Thread(target=self.io.speak, args=(text,), daemon=True).start()

    def speak_alert(self, text):
        now = time.monotonic()
        if now - self.last_speak_time < 8.0:
            return
        self.last_speak_time = now
        self.speak_async(text)
        self.alert = text

    # ---------------- goal / state machine ----------------

    def send_current_goal(self):
        wp = self.current_waypoint()
        if wp is None:
            self.advance()
            return
        self.state = "traveling"
        self.plan_empty_since = 0.0
        self.progress_pos = None
        self.progress_time = time.monotonic()
        self.message = f"前往第 {self.idx + 1}/{len(self.waypoints)} 站"
        self.set_mpc(True)
        if self.dry_run:
            self.sim_done_time = time.monotonic() + 1.5
            self.goal_sent_time = time.monotonic()
            self.goal_active = True
            self.status()
            return
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = "map"
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = float(wp["x"])
        goal.target_pose.pose.position.y = float(wp["y"])
        goal.target_pose.pose.position.z = 0.0
        q = quaternion_from_euler(0, 0, float(wp.get("yaw", 0.0)))
        goal.target_pose.pose.orientation.x = q[0]
        goal.target_pose.pose.orientation.y = q[1]
        goal.target_pose.pose.orientation.z = q[2]
        goal.target_pose.pose.orientation.w = q[3]
        try:
            self.move_base.send_goal(goal)
            self.goal_sent_time = time.monotonic()
            self.goal_active = True
            print(f"[runner] goal {self.idx + 1}/{len(self.waypoints)} -> "
                  f"({wp['x']:.2f}, {wp['y']:.2f}, yaw={wp.get('yaw', 0.0):.2f})")
        except Exception as exc:
            self.message = f"发送目标失败: {exc}"
            self.speak_alert("无法发送导航目标")
            self.advance()
            return
        self.status()

    def handle_arrival(self, reason):
        wp = self.current_waypoint()
        if wp is None:
            return
        self.goal_active = False
        if not self.dry_run:
            self.halt(cancel_goal=True, disable_mpc=True)
        self.message = f"已到达第 {self.idx + 1}/{len(self.waypoints)} 站（{reason}）"
        self.alert = ""
        self.plan_empty_since = 0.0
        self.progress_pos = None
        yaw_err = 0.0
        if not self.dry_run and self.tf_ok:
            try:
                _, _, yaw = self.lookup_pose()
                yaw_err = wrap_pi(float(wp.get("yaw", 0.0)) - yaw)
            except Exception:
                yaw_err = 0.0
        if not self.dry_run and abs(yaw_err) > self.arrival_yaw:
            self.start_turning(float(wp.get("yaw", 0.0)))
        else:
            self.start_acting()

    def start_turning(self, target_yaw):
        self.state = "turning"
        self.turn_start = time.monotonic()
        self.turn_target = target_yaw
        self.set_mpc(True)
        self.message = f"第 {self.idx + 1} 站原地修正朝向"
        self.status()

    def tick_turning(self):
        if self.dry_run:
            self.start_acting()
            return
        now = time.monotonic()
        if now - self.turn_start > 10.0:
            print("[runner] turn timeout, continue")
            self.halt(cancel_goal=False, disable_mpc=True)
            self.start_acting()
            return
        try:
            _, _, yaw = self.lookup_pose()
            err = wrap_pi(self.turn_target - yaw)
            if abs(err) < 0.10:
                self.halt(cancel_goal=False, disable_mpc=True)
                self.start_acting()
                return
            wz = max(-0.5, min(0.5, err * 1.5))
            twist = Twist()
            twist.angular.z = wz
            self.cmd_vel_pub.publish(twist)
        except Exception:
            pass

    def start_acting(self):
        wp = self.current_waypoint()
        if wp is None:
            self.advance()
            return
        self.state = "acting"
        self.stage_cancel.clear()
        self.stage_done.clear()
        self.skip_after_stage = False
        self.pause_after_stage = False
        self.message = f"第 {self.idx + 1}/{len(self.waypoints)} 站讲解/动作"
        self.status()
        self.stage_thread = threading.Thread(target=self._stage_worker, args=(wp,), daemon=True)
        self.stage_thread.start()

    def _say_texts(self, wp):
        texts = wp.get("say_texts") or []
        if isinstance(texts, str):
            texts = [texts]
        if not texts and wp.get("say_text"):
            texts = [wp.get("say_text")]
        return [t for t in texts if isinstance(t, str) and t.strip()]

    def _speech_seconds(self, texts):
        return sum(max(1.5, len(t) * 0.195) for t in texts) + 0.4

    def _speak_texts(self, texts):
        for text in texts:
            self.io.speak(text)
            time.sleep(0.15)

    def _wait_cancelable(self, seconds):
        end = time.monotonic() + max(0.0, seconds)
        while time.monotonic() < end:
            if self.stage_cancel.is_set() or rospy.is_shutdown():
                return False
            time.sleep(0.1)
        return True

    def _stage_worker(self, wp):
        arm_done = False
        try:
            texts = self._say_texts(wp)
            task = wp.get("task_type", "arm") or "arm"
            if task == "dance":
                dance_id = str(wp.get("dance_id", "") or "")
                keys = wp.get("dance_keys") or DANCE_KEYS.get(dance_id, [])
                duration = float(wp.get("dance_duration", 15))
                if not self.dry_run:
                    self.io.dance(keys, duration, self.stage_cancel)
                else:
                    self._wait_cancelable(min(2.0, duration))
                if not self.stage_cancel.is_set():
                    self._speak_texts(texts)
                    self._wait_cancelable(self._speech_seconds(texts))
            elif task == "arm" and int(wp.get("action_id", 25) or 25) in ACTION_NAME_MAP:
                speak_thread = threading.Thread(target=self._speak_texts, args=(texts,), daemon=True)
                speak_thread.start()
                if not self.stage_cancel.is_set() and not self.dry_run:
                    self.io.execute_arm(int(wp.get("action_id", 25)))
                arm_done = True
                if not self._wait_cancelable(2.0):
                    pass
                self._wait_cancelable(self._speech_seconds(texts))
            else:
                self._speak_texts(texts)
                self._wait_cancelable(self._speech_seconds(texts))
            if arm_done and not self.dry_run:
                self.io.reset_arm()
        except Exception as exc:
            print(f"[runner] stage error: {exc}")
        finally:
            self.stage_done.set()

    def advance(self):
        if self.stop_requested or not self.started:
            return
        self.stage_done.set()
        self.idx += 1
        self.stuck_count = 0
        if self.idx >= len(self.waypoints):
            self.loop_index += 1
            if self.repeat_count == 0 or self.loop_index < self.repeat_count:
                self.state = "waiting_interval"
                self.interval_start = time.monotonic()
                self.message = (f"第 {self.loop_index} 圈完成，"
                                f"{self.repeat_interval:.1f}s 后开始下一圈")
                self.status()
                return
            self.finish_done()
            return
        self.send_current_goal()

    def finish_done(self):
        self.halt(cancel_goal=True, disable_mpc=True)
        self.state = "done"
        self.message = "展览巡逻完成"
        self.alert = ""
        self.finished = True
        self.speak_async("展览巡逻完成")
        self.status()
        print("[runner] tour done")
        self.exit_after = time.monotonic() + 4.0

    def pause(self, reason="暂停导览"):
        if self.state in ("traveling", "turning", "recovering"):
            self.halt(cancel_goal=True, disable_mpc=True)
            self.pause_resume = "travel"
            self.state = "paused"
            self.message = reason
            self.status()
        elif self.state == "acting":
            # 讲解/动作阶段：立即进入 paused（不等 TTS 播完），并打断当前讲解。
            # 界面随即可以点"继续"，不会出现几十秒的灰色按钮。
            self.stage_cancel.set()
            self.pause_resume = "act"
            self.pause_after_stage = False
            self.state = "paused"
            self.message = "已暂停导览（讲解已中断）"
            self.status()
        elif self.state == "waiting_interval":
            self.pause_resume = "interval"
            self.state = "paused"
            self.message = reason
            self.status()
        elif self.state == "paused":
            self.message = "已在暂停状态"
        else:
            self.message = "当前无法暂停"

    def resume(self):
        if self.state == "paused":
            resume_kind = self.pause_resume
            self.pause_resume = ""
            if resume_kind == "advance":
                self.advance()
            elif resume_kind == "act":
                # 等被打断的讲解线程收尾，再重播本站讲解/动作。
                thread = self.stage_thread
                if thread is not None and thread.is_alive():
                    thread.join(timeout=2.0)
                self.stage_thread = None
                self.start_acting()
            elif resume_kind == "interval":
                self.interval_start = time.monotonic()
                self.state = "waiting_interval"
                self.message = "继续巡逻"
                self.status()
            else:
                self.send_current_goal()
        elif self.state == "paused_localization":
            if self.tf_ok:
                self.tf_recover_since = time.monotonic()
                self.send_current_goal()
        else:
            self.message = "当前无需继续"
            self.status()

    def skip(self):
        if self.state in ("traveling", "turning", "recovering"):
            self.halt(cancel_goal=True, disable_mpc=True)
            self.advance()
        elif self.state == "acting":
            self.skip_after_stage = True
            self.stage_cancel.set()
            self.message = "跳过当前讲解，准备前往下一站"
            self.status()
        elif self.state == "waiting_interval":
            self.idx = 0
            self.send_current_goal()
        else:
            self.message = "当前无法跳过"
            self.status()

    def stop(self, reason="用户停止导览"):
        if self.state in ("done", "stopped", "error"):
            return
        print(f"[runner] stop: {reason}")
        self.stop_requested = True
        self.stage_cancel.set()
        self.halt(cancel_goal=True, disable_mpc=True)
        if self.stage_thread is not None and self.stage_thread.is_alive():
            self.stage_thread.join(timeout=3.0)
        self.halt(cancel_goal=True, disable_mpc=True)
        self.state = "stopped"
        self.message = reason
        self.alert = ""
        self.started = False
        self.status()
        self.exit_after = time.monotonic() + 0.5

    # ---------------- tick ----------------

    def localization_pause(self):
        if self.state not in ("traveling", "turning"):
            return
        print("[runner] localization lost -> pause tour")
        self.halt(cancel_goal=True, disable_mpc=True)
        self.pause_resume = "travel"
        self.state = "paused_localization"
        self.message = "定位丢失，已暂停导览"
        self.speak_alert("定位异常，已暂停导览，请检查定位")
        self.status()

    def start_recover(self, reason):
        self.stuck_count += 1
        self.alert = reason
        self.speak_alert("前方受阻，请让一让")
        self.halt(cancel_goal=True, disable_mpc=True)
        self.clear_costmaps_once()
        print(f"[runner] recover #{self.stuck_count}: {reason}")
        if self.stuck_count > 2:
            self.message = "连续受阻，跳过当前站点"
            self.speak_alert("前方持续受阻，跳过该站点")
            self.advance()
            return
        self.recover_until = time.monotonic() + 2.0
        self.recover_reason = reason
        self.state = "recovering"
        self.message = f"受阻，{int(self.recover_until - time.monotonic())}s 后重试"
        self.status()

    def tick_traveling(self):
        wp = self.current_waypoint()
        if wp is None:
            self.advance()
            return
        now = time.monotonic()
        if self.dry_run:
            if now >= self.sim_done_time:
                self.handle_arrival("模拟到达")
            return
        state = self.move_base.get_state()
        if state == actionlib.GoalStatus.SUCCEEDED:
            self.handle_arrival("move_base 判定到达")
            return
        if state in (actionlib.GoalStatus.ABORTED,
                     actionlib.GoalStatus.REJECTED,
                     actionlib.GoalStatus.LOST):
            self.start_recover("move_base 无法到达目标")
            return
        if state == actionlib.GoalStatus.ACTIVE and self.tf_ok:
            try:
                x, y, _ = self.lookup_pose()
            except Exception:
                return
            dist = math.hypot(wp["x"] - x, wp["y"] - y)
            if dist < self.arrival_distance and now - self.goal_sent_time > 0.8:
                self.handle_arrival(f"距离达标 {dist:.2f}m")
                return
            if self.progress_pos is None:
                self.progress_pos = (x, y)
                self.progress_time = now
            else:
                moved = math.hypot(x - self.progress_pos[0], y - self.progress_pos[1])
                if moved > 0.10:
                    self.progress_pos = (x, y)
                    self.progress_time = now
                elif now - self.progress_time > 8.0:
                    self.start_recover("8s 无位移")
                    return
            if self.plan_len == 0 and now - self.goal_sent_time > 2.0:
                if self.plan_empty_since == 0.0:
                    self.plan_empty_since = now
                elif now - self.plan_empty_since > 3.0:
                    if now - self.last_clear_time > 8.0:
                        self.speak_alert("前方受阻，请让一让")
                        self.clear_costmaps_once()
                    self.plan_empty_since = now
            else:
                self.plan_empty_since = 0.0
        if (self.enable_scan_safety and self.scan_front_min < 0.28
                and now - self.last_scan_recover > 5.0):
            self.last_scan_recover = now
            self.start_recover("前方近距离障碍")

    def tick_acting(self):
        if not self.stage_done.is_set():
            return
        self.stage_thread = None
        if self.stop_requested:
            return
        if self.pause_after_stage:
            self.pause_after_stage = False
            self.pause_resume = "advance"
            self.state = "paused"
            self.message = "已暂停导览"
            self.status()
            return
        if self.skip_after_stage:
            self.skip_after_stage = False
            self.advance()
            return
        self.advance()

    def tick(self):
        now = time.monotonic()
        if self.state == "waiting":
            if now - self.create_time > 30.0:
                self.status("error", "等待导览命令超时", alert="超时")
                self.exit_after = now + 0.5
            return
        if self.state == "traveling":
            self.tick_traveling()
        elif self.state == "turning":
            self.tick_turning()
        elif self.state == "acting":
            self.tick_acting()
        elif self.state == "recovering":
            if now >= self.recover_until:
                self.state = "traveling"
                self.send_current_goal()
        elif self.state == "waiting_interval":
            if now - self.interval_start >= self.repeat_interval:
                self.idx = 0
                self.message = f"开始第 {self.loop_index + 1} 圈"
                self.send_current_goal()
        elif self.state == "paused_localization":
            if self.tf_ok and now - self.tf_recover_since > 1.5:
                print("[runner] localization stable -> resume tour")
                self.alert = ""
                self.send_current_goal()
        elif self.state in ("paused", "done", "stopped", "error"):
            return

    def run(self):
        rate = rospy.Rate(20)
        last_cmd_read = 0.0
        while not rospy.is_shutdown():
            now = time.monotonic()
            if now - last_cmd_read >= 0.1:
                self.read_cmd()
                last_cmd_read = now
            if not self.dry_run:
                self.update_tf_health()
                if (not self.tf_ok and self.tf_fail_since
                        and now - self.tf_fail_since > 2.0
                        and self.state in ("traveling", "turning")):
                    self.localization_pause()
            self.tick()
            if now - self.last_status_time >= 0.5:
                self.last_status_time = now
                self.status()
            if self.exit_after and now >= self.exit_after:
                break
            rate.sleep()
        try:
            self.halt(cancel_goal=True, disable_mpc=True)
        except Exception:
            pass
        self.status()

    def on_shutdown(self):
        try:
            self.stage_cancel.set()
            self.halt(cancel_goal=True, disable_mpc=True)
        except Exception:
            pass


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("network_interface", nargs="?", default="eth0")
    parser.add_argument("--cmd-file", default=CMD_FILE_DEFAULT)
    parser.add_argument("--status-file", default=STATUS_FILE_DEFAULT)
    parser.add_argument("--dry-run", action="store_true")
    return parser.parse_args()


def main():
    args = parse_args()
    rospy.init_node("exhibition_tour_runner", anonymous=False)
    try:
        runner = TourRunner(args)
        runner.run()
    except Exception as exc:
        print(f"[runner] fatal: {exc}")
        traceback.print_exc()
        try:
            atomic_write_json(args.status_file, {
                "state": "error",
                "message": f"runner fatal: {exc}",
                "alert": str(exc),
                "dry_run": args.dry_run,
                "pid": os.getpid(),
                "updated_at": time.time(),
            })
        except Exception:
            pass
        time.sleep(0.3)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
