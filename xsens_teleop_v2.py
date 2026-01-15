#!/usr/bin/env python3
"""
Xsens Teleoperation V2 - Threaded Body + Finger Tracking

Body tracking (segments 1-23) runs in the main thread for low latency.
Finger tracking (Manus gloves) runs in a separate thread to avoid blocking body.

Enabled by default (with graceful fallback if unavailable):
- Redis publishing for sim2sim
- Finger tracking + mapping
- Physical Inspire hand control (if reachable)

Usage:
    python xsens_teleop_v2.py --robot unitree_g1 --port 9763
    python xsens_teleop_v2.py --robot unitree_g1 --port 9763 --calibrate
    python xsens_teleop_v2.py --robot unitree_g1 --port 9763 --no_physical_hands  # Mapping only, no hardware
    python xsens_teleop_v2.py --robot unitree_g1 --port 9763 --no_fingers  # Disable finger tracking
    python xsens_teleop_v2.py --robot unitree_g1 --port 9763 --no_redis  # Disable Redis
"""

import sys
import os
import argparse
import time
import json
import threading
import queue
import select
import tty
import termios

# Add GMR_xsens to path
GMR_PATH = os.path.join(os.path.dirname(__file__), "GMR_xsens")
sys.path.insert(0, GMR_PATH)

import numpy as np
import mujoco as mj
from loop_rate_limiters import RateLimiter
from scipy.spatial.transform import Rotation

from general_motion_retargeting import GeneralMotionRetargeting as GMR
from general_motion_retargeting import RobotMotionViewer

from xsens_streamer import XsensStreamer
from udp_listener import decode_xsens_packet, get_finger_data_by_name, BODY_SEGMENT_IDS

# Optional Redis for sim2sim
try:
    import redis
    REDIS_AVAILABLE = True
except ImportError:
    REDIS_AVAILABLE = False

# Optional Inspire hand control (V2 with calibrated Metacarpal→Distal distance)
try:
    from inspire_hand_streamer_v2 import InspireHandStreamerV2, TeleVisionStyleMapper
    INSPIRE_AVAILABLE = True
except ImportError:
    INSPIRE_AVAILABLE = False


class KeyboardHandler:
    """Non-blocking keyboard input handler."""
    
    def __init__(self):
        self.old_settings = None
        self.enabled = True
        
    def __enter__(self):
        try:
            self.old_settings = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())
        except:
            self.enabled = False
        return self
    
    def __exit__(self, *args):
        if self.old_settings:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.old_settings)
    
    def get_key(self):
        """Check for keypress, return key or None if no key pressed."""
        if not self.enabled:
            return None
        if select.select([sys.stdin], [], [], 0)[0]:
            return sys.stdin.read(1)
        return None


def quat_to_euler(quat):
    """Convert quaternion [w,x,y,z] to euler [roll, pitch, yaw]"""
    r = Rotation.from_quat([quat[1], quat[2], quat[3], quat[0]])
    return r.as_euler('xyz')


def quat_rotate_inverse(quat, vec):
    """Rotate vector by inverse of quaternion [w,x,y,z]"""
    r = Rotation.from_quat([quat[1], quat[2], quat[3], quat[0]])
    return r.inv().apply(vec)


class FingerTrackingThread:
    """Separate thread for finger tracking to avoid blocking body motion.
    
    Uses V2 mapper with calibrated Metacarpal→Distal distance metric.
    Always runs finger mapping + Redis publishing.
    Physical Inspire hand control waits for 'sim2real_ready' key in Redis.
    """
    
    def __init__(self, inspire_left_ip, inspire_right_ip, redis_client=None, 
                 calibrate=False, no_physical_hands=False):
        self.redis_client = redis_client
        self.calibrate_mode = calibrate
        self.no_physical_hands = no_physical_hands
        
        # Shared data (protected by lock)
        self._lock = threading.Lock()
        self._latest_finger_data = None
        self._running = False
        
        # Physical hand control state - waits for sim2real_ready
        self._physical_hands_armed = False
        self._sim2real_check_interval = 1.0  # Check every 1 second
        self._last_sim2real_check = 0
        
        # Inspire hand controller - try to connect, graceful fallback
        self.inspire_streamer = None
        if INSPIRE_AVAILABLE and not no_physical_hands:
            try:
                self.inspire_streamer = InspireHandStreamerV2(
                    left_hand_ip=inspire_left_ip,
                    right_hand_ip=inspire_right_ip,
                    enable_left=True,
                    enable_right=True,
                    async_mode=True
                )
                print(f"[FingerThread] Inspire hands V2 connected: L={inspire_left_ip}, R={inspire_right_ip}")
                print(f"[FingerThread] Physical control WAITING for 'sim2real_ready' key in Redis...")
            except Exception as e:
                print(f"[FingerThread] Inspire hands not available ({e}) - physical control disabled")
                self.inspire_streamer = None
        elif no_physical_hands:
            print("[FingerThread] Physical Inspire hands disabled by flag")
        
        # Mapper V2 - uses Metacarpal→Distal dist_3d (calibrated)
        self.mapper = TeleVisionStyleMapper() if INSPIRE_AVAILABLE else None
        if not self.mapper:
            print("[FingerThread] WARNING: Inspire hand module not available, finger mapping disabled")
        
        # Latest angles for status display
        self.latest_left_angles = None
        self.latest_right_angles = None
        
        # Thread
        self._thread = None
        
        # Rate limiting for finger updates (100Hz max)
        self.target_fps = 100
    
    def set_finger_data(self, raw_decoded):
        """Called from main thread to provide new finger data."""
        if raw_decoded and raw_decoded.get('finger_segments'):
            with self._lock:
                self._latest_finger_data = raw_decoded
    
    def get_latest_angles(self):
        """Get latest computed angles for display."""
        with self._lock:
            return self.latest_left_angles, self.latest_right_angles
    
    def start(self):
        """Start the finger tracking thread."""
        self._running = True
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        print("[FingerThread] Started")
    
    def stop(self):
        """Stop the finger tracking thread."""
        self._running = False
        if self._thread:
            self._thread.join(timeout=2.0)
        if self.inspire_streamer:
            self.inspire_streamer.open_hands()
            time.sleep(0.3)
            self.inspire_streamer.stop()
        print("[FingerThread] Stopped")
    
    def calibrate_open(self, finger_data):
        """Calibrate OPEN hand distances."""
        if self.mapper:
            self.mapper.calibrate_open(finger_data)
    
    def calibrate_closed(self, finger_data):
        """Calibrate CLOSED hand distances."""
        if self.mapper:
            self.mapper.calibrate_closed(finger_data)
    
    def _check_sim2real_ready(self):
        """Check if sim2real_ready key exists in Redis."""
        if not self.redis_client:
            return False
        try:
            ready = self.redis_client.get("sim2real_ready")
            return ready is not None
        except Exception:
            return False
    
    def _run(self):
        """Main finger tracking loop (runs in separate thread)."""
        rate = RateLimiter(frequency=self.target_fps, warn=False)
        
        while self._running:
            # Check for sim2real_ready to arm physical hands (periodic check)
            if self.inspire_streamer and not self._physical_hands_armed:
                now = time.time()
                if now - self._last_sim2real_check >= self._sim2real_check_interval:
                    self._last_sim2real_check = now
                    if self._check_sim2real_ready():
                        self._physical_hands_armed = True
                        print("[FingerThread] sim2real_ready detected - PHYSICAL HANDS ARMED")
            
            # Get latest finger data
            with self._lock:
                raw_decoded = self._latest_finger_data
                self._latest_finger_data = None  # Consume
            
            if raw_decoded and self.mapper:
                try:
                    finger_data = get_finger_data_by_name(raw_decoded)
                    
                    # Map to Inspire angles
                    left_angles = self.mapper.map_to_inspire(finger_data, 'left')
                    right_angles = self.mapper.map_to_inspire(finger_data, 'right')
                    
                    # Store for display
                    with self._lock:
                        self.latest_left_angles = left_angles.copy()
                        self.latest_right_angles = right_angles.copy()
                    
                    # Send to Inspire hands ONLY if armed (sim2real_ready detected)
                    if self.inspire_streamer and self._physical_hands_armed:
                        if self.inspire_streamer.left_hand:
                            self.inspire_streamer.left_hand.set_angles(left_angles)
                        if self.inspire_streamer.right_hand:
                            self.inspire_streamer.right_hand.set_angles(right_angles)
                    
                    # Send to Redis (always, for sim2sim)
                    if self.redis_client:
                        robot_key = "unitree_g1_with_hands"
                        # Normalize to 0-1 range for sim2sim
                        left_normalized = (left_angles / 1000.0).tolist()
                        right_normalized = (right_angles / 1000.0).tolist()
                        # Append extra dim for 7-DOF compatibility
                        left_normalized.append(0.0)
                        right_normalized.append(0.0)
                        self.redis_client.set(f"action_hand_left_{robot_key}", json.dumps(left_normalized))
                        self.redis_client.set(f"action_hand_right_{robot_key}", json.dumps(right_normalized))
                
                except Exception as e:
                    pass  # Silently ignore errors to avoid spamming
            
            rate.sleep()


class XsensTeleopV2:
    """Main teleoperation class with threaded finger tracking."""
    
    def __init__(self, args):
        self.args = args
        
        # State: 'paused' or 'running'
        self.state = 'paused'
        
        # Initialize components
        self.streamer = None
        self.retargeter = None
        self.viewer = None
        self.redis_client = None
        self.finger_thread = None
        
        # State
        self.frame_count = 0
        self.start_time = None
        self.prev_root_pos = None
        self.prev_root_rot = None
        self.prev_time = None
    
    def setup(self):
        """Initialize all systems."""
        print("=" * 60)
        print("XSENS TELEOPERATION V2 (Threaded Finger Tracking)")
        print("=" * 60)
        
        # Redis - enabled by default, graceful fallback if unavailable
        if self.args.no_redis:
            print("[Main] Redis disabled by --no_redis flag")
            self.redis_client = None
        elif REDIS_AVAILABLE:
            try:
                self.redis_client = redis.Redis(
                    host=self.args.redis_host, 
                    port=self.args.redis_port, 
                    db=0
                )
                self.redis_client.ping()
                print(f"[Main] Redis connected: {self.args.redis_host}:{self.args.redis_port}")
            except Exception as e:
                print(f"[Main] Redis not available ({e}) - sim2sim disabled")
                self.redis_client = None
        else:
            print("[Main] Redis module not installed - sim2sim disabled")
            self.redis_client = None
        
        # Xsens streamer
        offsets_path = os.path.join(os.path.dirname(__file__), "GMR_xsens", "offsets.json")
        print(f"[Main] Starting Xsens streamer on port {self.args.port}...")
        self.streamer = XsensStreamer(
            ip=self.args.ip,
            port=self.args.port,
            offsets_path=offsets_path
        )
        self.streamer.start()
        
        # GMR retargeting
        print(f"[Main] Initializing GMR for {self.args.robot}...")
        self.retargeter = GMR(
            src_human="xsens_live",
            tgt_robot=self.args.robot,
            actual_human_height=self.args.human_height,
            verbose=True,
        )
        
        # MuJoCo viewer
        if not self.args.no_viewer:
            print("[Main] Starting MuJoCo viewer...")
            self.viewer = RobotMotionViewer(
                robot_type=self.args.robot, 
                motion_fps=self.args.fps
            )
        
        # Finger tracking thread - always on unless --no_fingers
        if not self.args.no_fingers:
            if not INSPIRE_AVAILABLE:
                print("[Main] WARNING: Inspire hand module not available, finger tracking disabled")
            else:
                self.finger_thread = FingerTrackingThread(
                    inspire_left_ip=self.args.inspire_left_ip,
                    inspire_right_ip=self.args.inspire_right_ip,
                    redis_client=self.redis_client,
                    calibrate=self.args.calibrate,
                    no_physical_hands=self.args.no_physical_hands
                )
                
                # Run calibration if requested
                if self.args.calibrate:
                    self._run_calibration()
                
                self.finger_thread.start()
        else:
            print("[Main] Finger tracking disabled by --no_fingers flag")
        
        print("\n" + "=" * 60)
        print("READY - Waiting for Xsens data...")
        print("Body tracking: Main thread (low latency)")
        if self.finger_thread:
            print("Finger tracking: Separate thread (non-blocking)")
            if self.finger_thread.inspire_streamer:
                print("Physical Inspire hands: CONNECTED (waiting for sim2real_ready)")
            else:
                print("Physical Inspire hands: DISABLED (mapping + Redis only)")
        else:
            print("Finger tracking: DISABLED")
        if self.redis_client:
            print(f"Redis: CONNECTED ({self.args.redis_host}:{self.args.redis_port})")
            print("  -> Set 'sim2real_ready' key to arm physical hands")
        else:
            print("Redis: DISABLED")
        print("\nControls:")
        print("  [p] - Toggle pause/unpause")
        print("  [any other key] - Exit program")
        print("\nState: PAUSED (press 'p' to start)")
        print("=" * 60 + "\n")
    
    def _run_calibration(self):
        """Interactive calibration for finger tracking (V2: open + closed)."""
        print("\n" + "=" * 60)
        print("FINGER CALIBRATION (Metacarpal→Distal distance)")
        print("=" * 60)
        
        # Step 1: Open hand calibration
        print("\nStep 1: Hold hands FULLY OPEN (fingers extended) and press Enter...")
        input()
        
        for _ in range(10):
            raw_decoded = self.streamer.get_raw_decoded()
            if raw_decoded and raw_decoded.get('finger_segments'):
                finger_data = get_finger_data_by_name(raw_decoded)
                self.finger_thread.calibrate_open(finger_data)
                break
            time.sleep(0.1)
        else:
            print("WARNING: No finger data received for open calibration")
        
        # Step 2: Closed fist calibration
        print("\nStep 2: Make a FIST (fingers curled) and press Enter...")
        input()
        
        for _ in range(10):
            raw_decoded = self.streamer.get_raw_decoded()
            if raw_decoded and raw_decoded.get('finger_segments'):
                finger_data = get_finger_data_by_name(raw_decoded)
                self.finger_thread.calibrate_closed(finger_data)
                break
            time.sleep(0.1)
        else:
            print("WARNING: No finger data received for closed calibration")
        
        print("\nCalibration complete!")
        print("=" * 60 + "\n")
    
    def run(self):
        """Main loop."""
        self.setup()
        
        rate = RateLimiter(frequency=self.args.fps, warn=False)
        self.start_time = time.time()
        last_print_time = self.start_time
        exit_requested = False
        
        def should_continue():
            if exit_requested:
                return False
            if self.viewer is not None:
                return self.viewer.viewer.is_running()
            return True
        
        try:
            with KeyboardHandler() as keyboard:
                while should_continue():
                    # Check for keyboard input
                    key = keyboard.get_key()
                    if key is not None:
                        if key.lower() == 'p':
                            # Toggle pause
                            if self.state == 'paused':
                                self.state = 'running'
                                print("\n>>> RUNNING - Streaming to robot")
                            else:
                                self.state = 'paused'
                                print("\n>>> PAUSED - Press 'p' to resume")
                        else:
                            # Any other key exits
                            print(f"\n>>> Key '{key}' pressed - Exiting...")
                            exit_requested = True
                            continue
                    
                    # Always get and pass finger data to finger thread (for display)
                    if self.finger_thread:
                        raw_decoded = self.streamer.get_raw_decoded()
                        self.finger_thread.set_finger_data(raw_decoded)
                    
                    # Only process body data when running
                    if self.state == 'running':
                        # Get body data (processed for GMR)
                        body_data = self.streamer.get_processed_body_data()
                        
                        if body_data is not None:
                            try:
                                # Retarget body motion
                                qpos = self.retargeter.retarget(body_data, offset_to_ground=True)
                                
                                root_pos = qpos[:3]
                                root_rot = qpos[3:7]
                                dof_pos = qpos[7:]
                                
                                # Update visualization
                                if self.viewer is not None:
                                    self.viewer.step(
                                        root_pos=root_pos,
                                        root_rot=root_rot,
                                        dof_pos=dof_pos,
                                        human_motion_data=None if self.args.fast else self.retargeter.scaled_human_data,
                                        rate_limit=not self.args.fast,
                                    )
                                
                                # Publish body to Redis
                                if self.redis_client is not None:
                                    self._publish_body_to_redis(root_pos, root_rot, dof_pos)
                                
                                self.frame_count += 1
                            
                            except Exception as e:
                                if self.frame_count < 5:
                                    print(f"Retarget error: {e}")
                    
                    # Print status
                    now = time.time()
                    if now - last_print_time >= 2.0:
                        self._print_status(now)
                        last_print_time = now
                    
                    rate.sleep()
        
        except KeyboardInterrupt:
            print("\nCtrl+C - Stopping...")
        
        finally:
            self.cleanup()
    
    def _publish_body_to_redis(self, root_pos, root_rot, dof_pos):
        """Publish body data to Redis for sim2sim."""
        current_time = time.time()
        
        # Compute velocities
        if self.prev_root_pos is not None and self.prev_time is not None:
            dt = current_time - self.prev_time
            if dt > 0:
                root_vel_world = (root_pos - self.prev_root_pos) / dt
                root_vel_local = quat_rotate_inverse(root_rot, root_vel_world)
                
                euler = quat_to_euler(root_rot)
                prev_euler = quat_to_euler(self.prev_root_rot)
                ang_vel_world = (euler - prev_euler) / dt
                ang_vel_local = quat_rotate_inverse(root_rot, ang_vel_world)
            else:
                root_vel_local = np.zeros(3)
                ang_vel_local = np.zeros(3)
                euler = quat_to_euler(root_rot)
        else:
            root_vel_local = np.zeros(3)
            ang_vel_local = np.zeros(3)
            euler = quat_to_euler(root_rot)
        
        self.prev_root_pos = root_pos.copy()
        self.prev_root_rot = root_rot.copy()
        self.prev_time = current_time
        
        # Build mimic_obs (35 dims)
        mimic_obs = np.concatenate([
            root_vel_local[:2],
            [root_pos[2]],
            euler[:2],
            [ang_vel_local[2]],
            dof_pos
        ])
        
        robot_key = "unitree_g1_with_hands"
        self.redis_client.set(f"action_body_{robot_key}", json.dumps(mimic_obs.tolist()))
        self.redis_client.set(f"action_neck_{robot_key}", json.dumps([0.0, 0.0]))
    
    def _print_status(self, now):
        """Print FPS and finger status."""
        elapsed = now - self.start_time
        if elapsed > 0:
            fps = self.frame_count / elapsed
            # Show state
            state_str = "RUNNING" if self.state == 'running' else "PAUSED"
            status = f"[{state_str}] FPS: {fps:.1f} ({self.frame_count} frames)"
            
            if self.finger_thread:
                # Show armed status
                if self.finger_thread.inspire_streamer:
                    if self.finger_thread._physical_hands_armed:
                        status += " [HANDS ARMED]"
                    else:
                        status += " [waiting sim2real]"
                
                left, right = self.finger_thread.get_latest_angles()
                if left is not None and right is not None:
                    status += f" | L=[{','.join(f'{int(v):4d}' for v in left)}]"
                    status += f" R=[{','.join(f'{int(v):4d}' for v in right)}]"
            
            print(status)
    
    def cleanup(self):
        """Clean up resources."""
        if self.finger_thread:
            self.finger_thread.stop()
        if self.streamer:
            self.streamer.stop()
        if self.viewer:
            self.viewer.close()
        
        # Clear Redis keys to reset state for next run
        if self.redis_client:
            try:
                keys_to_clear = [
                    "action_body_unitree_g1_with_hands",
                    "action_hand_left_unitree_g1_with_hands", 
                    "action_hand_right_unitree_g1_with_hands",
                    "action_neck_unitree_g1_with_hands",
                ]
                for key in keys_to_clear:
                    self.redis_client.delete(key)
                print("[Cleanup] Redis action keys cleared")
            except Exception as e:
                print(f"[Cleanup] Failed to clear Redis: {e}")
        
        elapsed = time.time() - self.start_time if self.start_time else 0
        if elapsed > 0:
            print(f"\nTotal: {self.frame_count} frames in {elapsed:.1f}s ({self.frame_count/elapsed:.1f} FPS)")


def main():
    parser = argparse.ArgumentParser(description="Xsens Teleoperation V2 (Threaded)")
    
    # Basic options
    parser.add_argument("--robot", choices=["unitree_g1", "unitree_h1_2"], default="unitree_g1")
    parser.add_argument("--port", type=int, default=9763, help="Xsens UDP port")
    parser.add_argument("--ip", type=str, default="0.0.0.0", help="IP to bind to")
    parser.add_argument("--human_height", type=float, default=1.8, help="Human height in meters")
    parser.add_argument("--fps", type=int, default=60, help="Target FPS")
    parser.add_argument("--fast", action="store_true", help="Fast mode: disable skeleton drawing")
    parser.add_argument("--no_viewer", action="store_true", help="Disable MuJoCo viewer")
    
    # Redis/sim2sim (enabled by default if Redis available)
    parser.add_argument("--no_redis", action="store_true", help="Disable Redis publishing")
    parser.add_argument("--redis_host", type=str, default="localhost", help="Redis host")
    parser.add_argument("--redis_port", type=int, default=6379, help="Redis port")
    
    # Finger tracking (enabled by default)
    parser.add_argument("--no_fingers", action="store_true", help="Disable finger tracking entirely")
    parser.add_argument("--no_physical_hands", action="store_true", help="Disable physical Inspire hands (still do mapping + Redis)")
    parser.add_argument("--inspire_left_ip", type=str, default="192.168.123.210", help="Left Inspire hand IP")
    parser.add_argument("--inspire_right_ip", type=str, default="192.168.123.211", help="Right Inspire hand IP")
    parser.add_argument("--calibrate", action="store_true", help="Run finger calibration on startup")
    
    args = parser.parse_args()
    
    teleop = XsensTeleopV2(args)
    teleop.run()


if __name__ == "__main__":
    main()

