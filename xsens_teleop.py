#!/usr/bin/env python3
"""
Xsens Teleoperation - Live motion retargeting from Xsens to Unitree G1.

Uses BVH-compatible data format and xsens_bvh_to_g1.json IK config.
This matches the format that works with GMR_xsens BVH processing.

Supports Manus glove finger tracking for Inspire dexterous hands.

Usage:
    python xsens_teleop.py --robot unitree_g1 --port 9763
    python xsens_teleop.py --robot unitree_g1 --port 9763 --fast      # Disable skeleton drawing (~65 FPS)
    python xsens_teleop.py --robot unitree_g1 --port 9763 --dynamics  # Enable physics
    python xsens_teleop.py --robot unitree_g1 --port 9763 --sim2sim   # Stream to TWIST2 sim2sim via Redis
    
    # With Inspire hand control:
    python xsens_teleop.py --robot unitree_g1 --port 9763 --inspire_hands
    python xsens_teleop.py --robot unitree_g1 --port 9763 --inspire_hands --inspire_left_ip 192.168.123.210 --inspire_right_ip 192.168.123.211
"""

import sys
import os
import argparse
import time
import json

# Add GMR_xsens to path (the fork that has Xsens BVH support)
GMR_PATH = os.path.join(os.path.dirname(__file__), "GMR_xsens")
sys.path.insert(0, GMR_PATH)

import numpy as np
import mujoco as mj
from loop_rate_limiters import RateLimiter
from scipy.spatial.transform import Rotation

from general_motion_retargeting import GeneralMotionRetargeting as GMR
from general_motion_retargeting import RobotMotionViewer

from xsens_streamer import XsensStreamer
from udp_listener import get_finger_data_by_name

# Optional Redis for sim2sim
try:
    import redis
    REDIS_AVAILABLE = True
except ImportError:
    REDIS_AVAILABLE = False

# Optional Inspire hand control
try:
    from inspire_hand_streamer import InspireHandStreamer, ManusToInspireMapper
    INSPIRE_AVAILABLE = True
except ImportError:
    INSPIRE_AVAILABLE = False


def quat_to_euler(quat):
    """Convert quaternion [w,x,y,z] to euler [roll, pitch, yaw]"""
    r = Rotation.from_quat([quat[1], quat[2], quat[3], quat[0]])  # scipy uses [x,y,z,w]
    return r.as_euler('xyz')  # roll, pitch, yaw


def quat_rotate_inverse(quat, vec):
    """Rotate vector by inverse of quaternion [w,x,y,z]"""
    r = Rotation.from_quat([quat[1], quat[2], quat[3], quat[0]])  # scipy uses [x,y,z,w]
    return r.inv().apply(vec)


def main():
    parser = argparse.ArgumentParser(description="Xsens to Robot Teleoperation")
    parser.add_argument("--robot", choices=["unitree_g1", "unitree_h1_2"], default="unitree_g1")
    parser.add_argument("--port", type=int, default=9763, help="Xsens UDP port")
    parser.add_argument("--ip", type=str, default="0.0.0.0", help="IP to bind to")
    parser.add_argument("--human_height", type=float, default=1.8, help="Human height in meters")
    parser.add_argument("--fps", type=int, default=60, help="Target FPS")
    parser.add_argument("--dynamics", action="store_true", help="Enable physics simulation")
    parser.add_argument("--fast", action="store_true", help="Fast mode: disable skeleton drawing (~65 FPS)")
    parser.add_argument("--sim2sim", action="store_true", help="Stream to TWIST2 sim2sim via Redis")
    parser.add_argument("--redis_host", type=str, default="localhost", help="Redis host for sim2sim")
    parser.add_argument("--redis_port", type=int, default=6379, help="Redis port for sim2sim")
    parser.add_argument("--no_viewer", action="store_true", help="Disable MuJoCo viewer (use with --sim2sim)")
    # Inspire hand control
    parser.add_argument("--inspire_hands", action="store_true", help="Enable Inspire hand control via Manus gloves")
    parser.add_argument("--inspire_left_ip", type=str, default="192.168.123.210", help="Left Inspire hand IP")
    parser.add_argument("--inspire_right_ip", type=str, default="192.168.123.211", help="Right Inspire hand IP")
    parser.add_argument("--inspire_dry_run", action="store_true", help="Don't send to Inspire hands, just compute angles")
    parser.add_argument("--inspire_calibrate", action="store_true", help="Run Inspire hand calibration on startup")
    args = parser.parse_args()
    
    print("=" * 60)
    print("XSENS TELEOPERATION (Direct Coordinate Transform)")
    print("Xsens: X-right, Y-forward, Z-up → GMR: X-forward, Y-left, Z-up")
    if args.fast:
        print("FAST MODE - Skeleton drawing disabled (~65 FPS)")
    if args.dynamics:
        print("DYNAMICS ENABLED - Physics simulation active")
    if args.sim2sim:
        print("SIM2SIM MODE - Streaming to TWIST2 via Redis")
    if args.inspire_hands:
        print("INSPIRE HANDS - Manus glove finger tracking enabled")
    print("=" * 60)
    
    # Initialize Redis if sim2sim mode
    redis_client = None
    if args.sim2sim:
        if not REDIS_AVAILABLE:
            print("ERROR: Redis not available. Install with: pip install redis")
            sys.exit(1)
        try:
            redis_client = redis.Redis(host=args.redis_host, port=args.redis_port, db=0)
            redis_client.ping()
            print(f"Connected to Redis at {args.redis_host}:{args.redis_port}")
        except Exception as e:
            print(f"ERROR: Could not connect to Redis: {e}")
            sys.exit(1)
    
    # Initialize Inspire hand controller if enabled
    inspire_streamer = None
    if args.inspire_hands:
        if not INSPIRE_AVAILABLE:
            print("ERROR: Inspire hand module not available.")
            sys.exit(1)
        try:
            inspire_streamer = InspireHandStreamer(
                left_hand_ip=args.inspire_left_ip,
                right_hand_ip=args.inspire_right_ip,
                enable_left=not args.inspire_dry_run,
                enable_right=not args.inspire_dry_run,
                async_mode=True
            )
            print(f"Inspire hands initialized: L={args.inspire_left_ip}, R={args.inspire_right_ip}")
            if args.inspire_dry_run:
                print("  (DRY RUN - not sending to hands)")
        except Exception as e:
            print(f"ERROR: Could not initialize Inspire hands: {e}")
            sys.exit(1)
    
    # Path to offsets.json calibration
    offsets_path = os.path.join(os.path.dirname(__file__), "GMR_xsens", "offsets.json")
    
    # 1. Initialize Xsens streamer with BVH-compatible output
    print(f"\n[1/3] Starting Xsens streamer on port {args.port}...")
    print(f"       Offsets: {offsets_path}")
    streamer = XsensStreamer(
        ip=args.ip, 
        port=args.port, 
        offsets_path=offsets_path
    )
    streamer.start()
    
    # 2. Initialize GMR with Xsens BVH config
    print(f"\n[2/3] Initializing GMR for {args.robot}...")
    retargeter = GMR(
        src_human="xsens_live",  # Use the T-pose IK config
        tgt_robot=args.robot,
        actual_human_height=args.human_height,  # In meters (Xsens UDP is in meters)
        verbose=True,
    )
    
    # 3. Initialize viewer (unless disabled)
    robot_motion_viewer = None
    if not args.no_viewer:
        print(f"\n[3/3] Starting MuJoCo viewer...")
        robot_motion_viewer = RobotMotionViewer(robot_type=args.robot, motion_fps=args.fps)
    else:
        print(f"\n[3/3] Viewer disabled")
    
    # Rate limiter
    rate = RateLimiter(frequency=args.fps, warn=False)
    
    # Calibrate Inspire hands if requested
    if inspire_streamer is not None and args.inspire_calibrate:
        print("\n" + "=" * 60)
        print("INSPIRE HAND CALIBRATION")
        print("Hold your hands OPEN (T-pose) and press Enter...")
        print("=" * 60)
        input()
        # Get a frame for calibration
        import time as _time
        for _ in range(10):  # Try a few times
            raw_decoded = streamer.get_raw_decoded()
            if raw_decoded and 'finger_segments' in raw_decoded and raw_decoded['finger_segments']:
                finger_data = get_finger_data_by_name(raw_decoded)
                inspire_streamer.calibrate(finger_data)
                print("Calibration complete!")
                break
            _time.sleep(0.1)
        else:
            print("WARNING: No finger data received for calibration")
    
    print("\n" + "=" * 60)
    print("READY - Waiting for Xsens data...")
    if args.inspire_hands:
        print("Inspire hand control active")
    print("Press Ctrl+C to stop")
    print("=" * 60 + "\n")
    
    frame_count = 0
    error_count = 0
    start_time = time.time()
    last_print_time = start_time
    
    # For velocity computation
    prev_root_pos = None
    prev_root_rot = None
    prev_time = None
    
    # For Inspire hand tracking
    inspire_left_angles = None
    inspire_right_angles = None
    
    # Determine loop condition
    def should_continue():
        if robot_motion_viewer is not None:
            return robot_motion_viewer.viewer.is_running()
        return True  # Keep running if no viewer
    
    try:
        while should_continue():
            # Get current frame from Xsens (in BVH-compatible format)
            body_data = streamer.get_processed_body_data()
            
            # Process Inspire hands if enabled
            if inspire_streamer is not None:
                raw_decoded = streamer.get_raw_decoded()
                if raw_decoded and 'finger_segments' in raw_decoded and raw_decoded['finger_segments']:
                    finger_data = get_finger_data_by_name(raw_decoded)
                    inspire_left_angles, inspire_right_angles = inspire_streamer.process_finger_data(finger_data)
            
            if body_data is not None:
                try:
                    # Retarget the motion
                    qpos = retargeter.retarget(body_data, offset_to_ground=True)
                    
                    root_pos = qpos[:3]
                    root_rot = qpos[3:7]  # [w, x, y, z]
                    dof_pos = qpos[7:]
                    
                    # Update visualization if viewer is active
                    if robot_motion_viewer is not None:
                        robot_motion_viewer.step(
                            root_pos=root_pos,
                            root_rot=root_rot,
                            dof_pos=dof_pos,
                            human_motion_data=None if args.fast else retargeter.scaled_human_data,
                            rate_limit=not args.fast,
                        )
                        
                        # Run physics simulation if dynamics enabled
                        if args.dynamics:
                            mj.mj_step(robot_motion_viewer.model, robot_motion_viewer.data)
                            robot_motion_viewer.viewer.sync()
                    
                    # Publish to Redis for sim2sim
                    if redis_client is not None:
                        current_time = time.time()
                        
                        # Compute velocities
                        if prev_root_pos is not None and prev_time is not None:
                            dt = current_time - prev_time
                            if dt > 0:
                                # Linear velocity in world frame
                                root_vel_world = (root_pos - prev_root_pos) / dt
                                # Transform to local frame
                                root_vel_local = quat_rotate_inverse(root_rot, root_vel_world)
                                
                                # Angular velocity (simplified - from quaternion difference)
                                # For now, use zeros or approximate
                                euler = quat_to_euler(root_rot)
                                prev_euler = quat_to_euler(prev_root_rot)
                                ang_vel_world = (euler - prev_euler) / dt
                                # Transform to local frame
                                ang_vel_local = quat_rotate_inverse(root_rot, ang_vel_world)
                            else:
                                root_vel_local = np.zeros(3)
                                ang_vel_local = np.zeros(3)
                                euler = quat_to_euler(root_rot)
                        else:
                            root_vel_local = np.zeros(3)
                            ang_vel_local = np.zeros(3)
                            euler = quat_to_euler(root_rot)
                        
                        prev_root_pos = root_pos.copy()
                        prev_root_rot = root_rot.copy()
                        prev_time = current_time
                        
                        # Build mimic_obs (35 dims):
                        # root_vel_local_xy (2) + root_pos_z (1) + roll_pitch (2) + yaw_ang_vel (1) + dof_pos (29)
                        mimic_obs = np.concatenate([
                            root_vel_local[:2],      # xy velocity in local frame
                            [root_pos[2]],           # z position (height)
                            euler[:2],               # roll, pitch
                            [ang_vel_local[2]],      # yaw angular velocity
                            dof_pos                  # 29 DOF positions
                        ])
                        
                        # Publish to Redis
                        robot_key = "unitree_g1_with_hands"
                        redis_client.set(f"action_body_{robot_key}", json.dumps(mimic_obs.tolist()))
                        
                        # Hand data: use Inspire angles if available, otherwise zeros
                        # Inspire angles are [Little, Ring, Middle, Index, Thumb_Bend, Thumb_Rotate] (6 DOF)
                        # Redis expects 7 DOF - append a zero for compatibility
                        if inspire_left_angles is not None:
                            left_hand_data = np.append(inspire_left_angles / 2000.0, 0.0).tolist()  # Normalize to 0-1
                        else:
                            left_hand_data = np.zeros(7).tolist()
                        
                        if inspire_right_angles is not None:
                            right_hand_data = np.append(inspire_right_angles / 2000.0, 0.0).tolist()  # Normalize to 0-1
                        else:
                            right_hand_data = np.zeros(7).tolist()
                        
                        redis_client.set(f"action_hand_left_{robot_key}", json.dumps(left_hand_data))
                        redis_client.set(f"action_hand_right_{robot_key}", json.dumps(right_hand_data))
                        redis_client.set(f"action_neck_{robot_key}", json.dumps(np.zeros(2).tolist()))
                    
                    frame_count += 1
                    error_count = 0  # Reset on success
                    
                except Exception as e:
                    error_count += 1
                    if error_count <= 5:  # Only print first 5 errors
                        print(f"Retarget error: {e}")
                    elif error_count == 6:
                        print("(Suppressing further errors...)")
            
            # Print FPS every 2 seconds
            now = time.time()
            if now - last_print_time >= 2.0:
                elapsed = now - start_time
                if elapsed > 0:
                    fps = frame_count / elapsed
                    print(f"FPS: {fps:.1f} ({frame_count} frames)")
                last_print_time = now
            
            rate.sleep()
            
    except KeyboardInterrupt:
        print("\nStopping...")
    finally:
        streamer.stop()
        if robot_motion_viewer is not None:
            robot_motion_viewer.close()
        if inspire_streamer is not None:
            inspire_streamer.open_hands()
            time.sleep(0.3)
            inspire_streamer.stop()
        
        elapsed = time.time() - start_time
        if elapsed > 0:
            print(f"\nTotal: {frame_count} frames in {elapsed:.1f}s ({frame_count/elapsed:.1f} FPS)")


if __name__ == "__main__":
    main()
