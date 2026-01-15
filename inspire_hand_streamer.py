#!/usr/bin/env python3
"""
Inspire Hand Streamer - Streams Manus glove finger data to Inspire RH56 hands.

Receives finger tracking data from Xsens/Manus UDP stream and converts
quaternion orientations to Inspire hand joint angles.

Based on inspire_hand_wrapper.py from twist2_docker.
"""

import socket
import struct
import numpy as np
import threading
import queue
import time
from scipy.spatial.transform import Rotation as R


class InspireHandController:
    """Controller for a single Inspire Hand via Modbus TCP
    
    Based on twist2_docker implementation with async mode support.
    """
    
    # Register addresses
    SET_ANGLE_REG = 1486  # Write angles
    GET_ANGLE_REG = 1546  # Read angles
    
    # Angle range (0=closed, 1000=open for fingers)
    ANGLE_MIN = 0
    ANGLE_MAX = 1000
    
    # Modbus constants
    PORT = 6000
    UNIT_ID = 1
    TIMEOUT = 2.0
    
    # DOF names: [Little, Ring, Middle, Index, Thumb_Bend, Thumb_Rotate]
    DOF_NAMES = ['Little', 'Ring', 'Middle', 'Index', 'Thumb_Bend', 'Thumb_Rotate']
    NUM_DOFS = 6
    
    # Async constants
    MAX_QUEUE_SIZE = 10
    
    def __init__(self, ip, port=PORT, timeout=TIMEOUT, async_mode=True):
        """
        Initialize Inspire Hand controller
        
        Args:
            ip: IP address of the hand
            port: Modbus TCP port (default 6000)
            timeout: Socket timeout in seconds
            async_mode: If True, commands are queued and sent in background thread
        """
        self.ip = ip
        self.port = port
        self.timeout = timeout
        self.async_mode = async_mode
        self.sock = None
        self.transaction_id = 0
        
        # Async mode
        self.command_queue = queue.Queue(maxsize=self.MAX_QUEUE_SIZE)
        self.worker_thread = None
        self.running = False
        
        if self.async_mode:
            self._start_worker_thread()
    
    def _start_worker_thread(self):
        """Start background worker thread for async mode"""
        self.running = True
        self.worker_thread = threading.Thread(target=self._worker_thread, daemon=True)
        self.worker_thread.start()
    
    def _worker_thread(self):
        """Background worker that processes queued commands"""
        while self.running:
            try:
                command = self.command_queue.get(timeout=0.1)
                if command is None:  # Sentinel to stop thread
                    break
                
                func_code, reg_addr, data_to_send = command
                
                # Reconnect for each command (Inspire hands expect this)
                if self._connect():
                    self._send_modbus_command_raw(func_code, reg_addr, data_to_send)
                
                self.command_queue.task_done()
                
            except queue.Empty:
                continue
            except Exception as e:
                print(f"[INSPIRE ASYNC ERROR] Hand {self.ip}: {e}")
                self.disconnect()
    
    def _connect(self):
        """Establish TCP connection"""
        try:
            if self.sock:
                self.sock.close()
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.sock.settimeout(self.timeout)
            self.sock.connect((self.ip, self.port))
            return True
        except socket.error as e:
            print(f"[INSPIRE ERROR] Failed to connect to {self.ip}:{self.port} - {e}")
            self.sock = None
            return False
    
    def disconnect(self):
        """Close TCP connection"""
        if self.sock:
            try:
                self.sock.close()
            except:
                pass
            self.sock = None
    
    def _send_modbus_command(self, function_code, start_address, data):
        """Send Modbus command (async or blocking)"""
        if self.async_mode:
            try:
                if self.command_queue.qsize() >= self.MAX_QUEUE_SIZE:
                    try:
                        self.command_queue.get_nowait()
                    except queue.Empty:
                        pass
                self.command_queue.put((function_code, start_address, data))
                return True
            except Exception as e:
                print(f"[INSPIRE ERROR] Failed to queue command: {e}")
                return False
        else:
            if not self.sock or self.sock.fileno() == -1:
                if not self._connect():
                    return None
            return self._send_modbus_command_raw(function_code, start_address, data)
    
    def _send_modbus_command_raw(self, function_code, start_address, data):
        """Send Modbus TCP command (raw, blocking)"""
        try:
            self.transaction_id += 1
            if self.transaction_id > 65535:
                self.transaction_id = 1
            
            # Build Modbus TCP message
            if function_code == 0x03:  # Read Holding Registers
                count = data
                pdu = struct.pack(">BHH", function_code, start_address, count)
            elif function_code == 0x06:  # Write Single Register
                value = data
                pdu = struct.pack(">BHH", function_code, start_address, value)
            elif function_code == 0x10:  # Write Multiple Registers
                values = data if isinstance(data, (list, np.ndarray)) else [data]
                count = len(values)
                byte_count = count * 2
                pdu = struct.pack(">BHHB", function_code, start_address, count, byte_count)
                for val in values:
                    pdu += struct.pack(">H", int(val))
            else:
                return None
            
            # MBAP Header
            mbap = struct.pack(">HHHB", 
                             self.transaction_id,
                             0,
                             len(pdu) + 1,
                             self.UNIT_ID)
            
            message = mbap + pdu
            
            self.sock.sendall(message)
            response = self.sock.recv(1024)
            
            # Close socket after each command (Inspire hands expect this!)
            if self.sock:
                self.sock.close()
                self.sock = None
            
            if len(response) < 8:
                return None
            
            resp_func_code = response[7]
            if resp_func_code & 0x80:
                return None
            
            return response[7:]
            
        except socket.timeout:
            self.disconnect()
            return None
        except socket.error as e:
            self.disconnect()
            return None
        except Exception as e:
            self.disconnect()
            return None
    
    def set_angles(self, angles):
        """
        Set all 6 DOF angles
        
        Args:
            angles: Array of 6 angles (0-1000 range, 0=closed, 1000=open)
        """
        if len(angles) != self.NUM_DOFS:
            print(f"[INSPIRE ERROR] Expected {self.NUM_DOFS} angles, got {len(angles)}")
            return False
        
        angles_clamped = np.clip(angles, self.ANGLE_MIN, self.ANGLE_MAX).astype(np.int16)
        return self._send_modbus_command(0x10, self.SET_ANGLE_REG, angles_clamped.tolist())
    
    def set_position_normalized(self, position):
        """
        Set hand position with normalized value (0.0 to 1.0)
        
        Args:
            position: 0.0 = fully open, 1.0 = fully closed
        """
        position = np.clip(position, 0.0, 1.0)
        angles = position * self.ANGLE_MAX
        angles = np.full(self.NUM_DOFS, angles, dtype=np.int16)
        angles[5] = 1000  # Thumb rotate neutral
        return self.set_angles(angles)
    
    def open_hand(self):
        """Open hand completely (all fingers at 1000)"""
        return self.set_angles(np.full(self.NUM_DOFS, self.ANGLE_MAX, dtype=np.int16))
    
    def close_hand(self):
        """Close hand completely (all fingers at 0)"""
        angles = np.zeros(self.NUM_DOFS, dtype=np.int16)
        angles[5] = 500  # Thumb rotate neutral for fist
        return self.set_angles(angles)
    
    def stop(self):
        """Stop async worker thread"""
        if self.async_mode and self.running:
            self.running = False
            self.command_queue.put(None)
            if self.worker_thread:
                self.worker_thread.join(timeout=2.0)
        self.disconnect()


class ManusToInspireMapper:
    """Maps Manus glove data to Inspire hand angles using DISTANCE-BASED approach.
    
    Like TeleVision/Apple Vision Pro: measures fingertip-to-palm distance
    in wrist-relative coordinates to determine curl.
    
    Output: 6 DOF angles [Little, Ring, Middle, Index, Thumb_Bend, Thumb_Rotate]
    """
    
    def __init__(self):
        # Finger mapping: Manus fingers → Inspire DOF index
        # Inspire order: [Little, Ring, Middle, Index, Thumb_Bend, Thumb_Rotate]
        self.finger_to_inspire_idx = {
            'pinky': 0,   # Little
            'ring': 1,    # Ring
            'middle': 2,  # Middle
            'index': 3,   # Index
            'thumb': 4,   # Thumb_Bend (index 5 is Thumb_Rotate)
        }
        
        # Distance calibration (fingertip-to-wrist distance in wrist-local frame)
        # Calibrated from live Manus data:
        # - Open hand: ~15-17cm for fingers
        # - Peace sign curled (pinky/ring): ~11.7-12.3cm
        # Using peace sign as "closed" reference since that's the target pose
        self.dist_open = {  # Distance when finger is fully extended (meters)
            'pinky': 0.15, 'ring': 0.16, 'middle': 0.17, 'index': 0.17, 'thumb': 0.10
        }
        self.dist_closed = {  # Distance when finger is curled (meters)
            # Peace sign distances are the reference for "closed" state
            'pinky': 0.12, 'ring': 0.13, 'middle': 0.12, 'index': 0.12, 'thumb': 0.05
        }
        
        # Smoothing
        self.smoothing_alpha = 0.3
        self.prev_angles = {'left': None, 'right': None}
    
    def calibrate(self, finger_data):
        """Calibrate distance ranges from current pose (should be open hand).
        
        Args:
            finger_data: Output from get_finger_data_by_name()
        """
        print("[ManusToInspire] Calibrating OPEN hand distances...")
        
        for hand in ['left', 'right']:
            hand_data = finger_data.get(hand, {})
            wrist_pos = self._get_wrist_position(hand_data)
            if wrist_pos is None:
                continue
            
            for finger in ['thumb', 'index', 'middle', 'ring', 'pinky']:
                tip_pos = self._get_fingertip_position(hand_data, finger)
                if tip_pos is not None:
                    # Get wrist-relative position
                    wrist_quat = hand_data.get('wrist', {}).get('quaternion')
                    rel_tip = self._to_wrist_relative(tip_pos, wrist_pos, wrist_quat)
                    dist = np.linalg.norm(rel_tip)
                    self.dist_open[finger] = dist
                    print(f"  {hand} {finger}: open dist = {dist:.3f}m")
        
        print("[ManusToInspire] Calibration complete. Now curl fingers to calibrate closed distances.")
    
    def _get_wrist_position(self, hand_data):
        """Get wrist position from hand data."""
        wrist = hand_data.get('wrist')
        if wrist and 'position' in wrist:
            return np.array(wrist['position'])
        return None
    
    def _get_fingertip_position(self, hand_data, finger):
        """Get fingertip position for a finger.
        
        Uses the segment with MAXIMUM Z coordinate (farthest from wrist)
        instead of assuming last segment, because left hand DIP data
        has incorrect positions in some Manus streams.
        """
        segs = hand_data.get(finger, [])
        if not segs:
            return None
        
        # Find segment with maximum Z (farthest from palm)
        best_seg = None
        max_z = float('-inf')
        for seg in segs:
            if 'position' in seg:
                z = seg['position'][2]
                if z > max_z:
                    max_z = z
                    best_seg = seg
        
        if best_seg and 'position' in best_seg:
            return np.array(best_seg['position'])
        return None
    
    def _to_wrist_relative(self, pos, wrist_pos, wrist_quat):
        """Transform position to wrist-relative coordinates.
        
        Like TeleVision: rel_pos = wrist_inv @ (pos - wrist_pos)
        """
        # Translate to wrist origin
        rel_pos = pos - wrist_pos
        
        # Rotate to wrist frame
        if wrist_quat is not None:
            w, x, y, z = wrist_quat
            wrist_rot = R.from_quat([x, y, z, w])  # scipy uses xyzw
            # Apply inverse rotation to get wrist-local coordinates
            rel_pos = wrist_rot.inv().apply(rel_pos)
        
        return rel_pos
    
    def _compute_finger_curl_distance(self, hand_data, finger_name, wrist_pos, wrist_quat):
        """Compute finger curl using DISTANCE-BASED approach (like TeleVision).
        
        Measures fingertip-to-wrist distance in wrist-relative coordinates.
        Larger distance = extended, smaller distance = curled.
        
        Args:
            hand_data: Dict with finger segment lists and wrist
            finger_name: 'thumb', 'index', etc.
            wrist_pos: Wrist position [x, y, z]
            wrist_quat: Wrist quaternion [w, x, y, z]
        
        Returns:
            Curl value 0-1000 (0=open, 1000=closed)
        """
        # Get fingertip position
        tip_pos = self._get_fingertip_position(hand_data, finger_name)
        if tip_pos is None or wrist_pos is None:
            return 500  # Neutral if no data
        
        # Transform to wrist-relative coordinates
        rel_tip = self._to_wrist_relative(tip_pos, wrist_pos, wrist_quat)
        
        # Compute distance from wrist
        dist = np.linalg.norm(rel_tip)
        
        # Get calibrated distance ranges
        dist_open = self.dist_open.get(finger_name, 0.14)
        dist_closed = self.dist_closed.get(finger_name, 0.05)
        
        # Map distance to curl: larger dist = open (0), smaller dist = curled (1000)
        # normalized = (dist_open - dist) / (dist_open - dist_closed)
        # 0 = open (dist == dist_open), 1 = curled (dist == dist_closed)
        if dist_open == dist_closed:
            normalized = 0.5
        else:
            normalized = (dist_open - dist) / (dist_open - dist_closed)
        
        normalized = np.clip(normalized, 0.0, 1.0)
        
        return int(normalized * 1000)
    
    def _compute_thumb_curl(self, thumb_segments, hand, wrist_quat=None):
        """Compute thumb curl using X axis (different from other fingers).
        
        Left and right thumbs are MIRRORED:
        - Right thumb: X ~ -60° (extended) to -75° (bent) - more negative = bent
        - Left thumb:  X ~ +9° (extended) to +25° (bent) - more positive = bent
        
        Args:
            thumb_segments: List of thumb segment dicts
            hand: 'left' or 'right'
            wrist_quat: Wrist quaternion for reference (currently unused for thumb)
        
        Returns:
            Curl value 0-1000 for INTERNAL use (0=open, 1000=closed)
            Note: This gets INVERTED in map_to_inspire() for Inspire hand convention
        """
        if not thumb_segments or len(thumb_segments) < 2:
            return 0
        
        # Use MCP (middle segment) as primary curl indicator
        mcp_seg = thumb_segments[1] if len(thumb_segments) > 1 else thumb_segments[0]
        quat = mcp_seg['quaternion']
        w, x, y, z = quat
        rot = R.from_quat([x, y, z, w])
        euler = rot.as_euler('xyz')  # radians
        
        x_angle_deg = np.degrees(euler[0])  # X rotation in degrees
        
        if hand == 'right':
            # Right thumb: -55° (extended) to -62° (bent)
            # Tighter range for more responsive mapping
            thumb_extended = -55.0
            thumb_bent = -62.0
            # More negative = more bent
            normalized = (thumb_extended - x_angle_deg) / (thumb_extended - thumb_bent)
        else:  # left
            # Left thumb orientation varies by pose
            # More positive = more bent
            if x_angle_deg > 80:  # High angle pose (open hands style)
                thumb_extended = 110.0
                thumb_bent = 125.0  # Tighter range
                normalized = (x_angle_deg - thumb_extended) / (thumb_bent - thumb_extended)
            else:  # Low angle pose (peace sign style)
                thumb_extended = 9.0
                thumb_bent = 25.0  # Tighter range for responsive mapping
                normalized = (x_angle_deg - thumb_extended) / (thumb_bent - thumb_extended)
        
        normalized = np.clip(normalized, 0.0, 1.0)
        
        return int(normalized * 1000)
    
    def _compute_thumb_rotation(self, hand_data, wrist_pos, wrist_quat, hand):
        """Compute thumb rotation (abduction/adduction).
        
        Measures how close the thumb tip is to the ring finger tip.
        Using ring finger because in poses like peace sign, the ring is curled
        and the thumb should be near it for opposition.
        
        - Thumb close to ring finger = opposition/into palm = 0
        - Thumb far from ring finger = away from palm = 1000
        
        Args:
            hand_data: Dict with finger segment lists
            wrist_pos: Wrist position
            wrist_quat: Wrist quaternion
            hand: 'left' or 'right'
        
        Returns:
            Rotation value 0-1000
        """
        thumb_tip = self._get_fingertip_position(hand_data, 'thumb')
        ring_tip = self._get_fingertip_position(hand_data, 'ring')
        
        if thumb_tip is None or ring_tip is None or wrist_pos is None:
            return 500  # Neutral
        
        # Get positions in wrist-relative coordinates
        rel_thumb = self._to_wrist_relative(thumb_tip, wrist_pos, wrist_quat)
        rel_ring = self._to_wrist_relative(ring_tip, wrist_pos, wrist_quat)
        
        # Distance between thumb and ring finger tips
        # Smaller distance = thumb into palm (opposition) = 0
        # Larger distance = thumb away from palm = 1000
        thumb_ring_dist = np.linalg.norm(rel_thumb - rel_ring)
        
        # Calibrated ranges (meters):
        # - Peace sign opposition (thumb near curled ring): ~0.04-0.05m
        # - Open (thumb away from ring): ~0.10-0.12m
        dist_opposition = 0.04  # maps to 0
        dist_away = 0.10       # maps to 1000
        
        normalized = (thumb_ring_dist - dist_opposition) / (dist_away - dist_opposition)
        normalized = np.clip(normalized, 0.0, 1.0)
        
        return int(normalized * 1000)
    
    def map_to_inspire(self, finger_data, hand):
        """Map Manus finger data to Inspire hand angles.
        
        Args:
            finger_data: Output from get_finger_data_by_name() for one hand
            hand: 'left' or 'right'
        
        Returns:
            Array of 6 angles [Little, Ring, Middle, Index, Thumb_Bend, Thumb_Rotate]
            
        Note: Inspire hand convention is INVERTED:
            0 = closed (curled), 1000 = open (extended)
        """
        angles = np.zeros(6, dtype=np.int16)
        
        hand_data = finger_data.get(hand, {})
        
        # Get wrist position and quaternion for distance-based curl
        wrist_pos = self._get_wrist_position(hand_data)
        wrist_seg = hand_data.get('wrist')
        wrist_quat = wrist_seg['quaternion'] if wrist_seg and 'quaternion' in wrist_seg else None
        
        # Compute curl for fingers (not thumb) using DISTANCE-BASED approach
        for finger, inspire_idx in self.finger_to_inspire_idx.items():
            if finger == 'thumb':
                continue  # Handle thumb separately
            curl = self._compute_finger_curl_distance(hand_data, finger, wrist_pos, wrist_quat)
            # INVERT: 0 (open in our calc) -> 1000 (open in Inspire)
            #         1000 (curled in our calc) -> 0 (curled in Inspire)
            angles[inspire_idx] = 1000 - curl
        
        # Thumb uses X-angle based curl (distance doesn't capture bend well)
        # Same convention as fingers: 0 = bent/closed, 1000 = open/extended
        thumb_segs = hand_data.get('thumb', [])
        thumb_curl = self._compute_thumb_curl(thumb_segs, hand, wrist_quat)
        angles[4] = 1000 - thumb_curl  # Invert: our curl 1000 (bent) → Inspire 0 (bent)
        
        # Compute thumb rotation using X-coordinate (lateral position)
        thumb_rot = self._compute_thumb_rotation(hand_data, wrist_pos, wrist_quat, hand)
        angles[5] = thumb_rot
        
        # Apply smoothing
        if self.prev_angles[hand] is not None:
            angles = (self.smoothing_alpha * angles + 
                     (1 - self.smoothing_alpha) * self.prev_angles[hand]).astype(np.int16)
        self.prev_angles[hand] = angles.copy()
        
        return angles


class InspireHandStreamer:
    """Streams Manus glove data to Inspire hands.
    
    Combines UDP finger data reception with Inspire hand control.
    """
    
    def __init__(self, 
                 left_hand_ip="192.168.123.210",
                 right_hand_ip="192.168.123.211",
                 xsens_port=9763,
                 enable_left=True,
                 enable_right=True,
                 async_mode=True):
        """
        Initialize the Inspire hand streamer.
        
        Args:
            left_hand_ip: IP address for left Inspire hand
            right_hand_ip: IP address for right Inspire hand
            xsens_port: UDP port for Xsens/Manus data
            enable_left: Enable left hand control
            enable_right: Enable right hand control
            async_mode: Use async mode for non-blocking hand control
        """
        self.xsens_port = xsens_port
        self.enable_left = enable_left
        self.enable_right = enable_right
        
        # Manus to Inspire mapper
        self.mapper = ManusToInspireMapper()
        
        # Initialize Inspire hand controllers
        self.left_hand = None
        self.right_hand = None
        
        if enable_left:
            try:
                self.left_hand = InspireHandController(
                    left_hand_ip, async_mode=async_mode
                )
                print(f"[InspireStreamer] Left hand connected: {left_hand_ip}")
            except Exception as e:
                print(f"[InspireStreamer] Left hand failed: {e}")
        
        if enable_right:
            try:
                self.right_hand = InspireHandController(
                    right_hand_ip, async_mode=async_mode
                )
                print(f"[InspireStreamer] Right hand connected: {right_hand_ip}")
            except Exception as e:
                print(f"[InspireStreamer] Right hand failed: {e}")
        
        # State
        self._running = False
        self._lock = threading.Lock()
        self._latest_left_angles = None
        self._latest_right_angles = None
    
    def calibrate(self, finger_data):
        """Calibrate the mapper with current pose (should be open hands)."""
        self.mapper.calibrate(finger_data)
    
    def process_finger_data(self, finger_data):
        """Process finger data and send to Inspire hands.
        
        Args:
            finger_data: Output from get_finger_data_by_name()
        
        Returns:
            Tuple of (left_angles, right_angles) or (None, None) if no data
        """
        left_angles = None
        right_angles = None
        
        if finger_data is None:
            return None, None
        
        # Map left hand
        if self.enable_left and self.left_hand:
            left_angles = self.mapper.map_to_inspire(finger_data, 'left')
            self.left_hand.set_angles(left_angles)
            with self._lock:
                self._latest_left_angles = left_angles.copy()
        
        # Map right hand
        if self.enable_right and self.right_hand:
            right_angles = self.mapper.map_to_inspire(finger_data, 'right')
            self.right_hand.set_angles(right_angles)
            with self._lock:
                self._latest_right_angles = right_angles.copy()
        
        return left_angles, right_angles
    
    def get_latest_angles(self):
        """Get the latest angles sent to each hand."""
        with self._lock:
            return (
                self._latest_left_angles.copy() if self._latest_left_angles is not None else None,
                self._latest_right_angles.copy() if self._latest_right_angles is not None else None
            )
    
    def open_hands(self):
        """Open both hands."""
        if self.left_hand:
            self.left_hand.open_hand()
        if self.right_hand:
            self.right_hand.open_hand()
    
    def close_hands(self):
        """Close both hands."""
        if self.left_hand:
            self.left_hand.close_hand()
        if self.right_hand:
            self.right_hand.close_hand()
    
    def stop(self):
        """Stop the streamer and clean up."""
        self._running = False
        if self.left_hand:
            self.left_hand.stop()
        if self.right_hand:
            self.right_hand.stop()
        print("[InspireStreamer] Stopped")


def main():
    """Test the Inspire hand streamer with live Manus data."""
    import argparse
    from udp_listener import decode_xsens_packet, get_finger_data_by_name
    
    parser = argparse.ArgumentParser(description="Inspire Hand Streamer - Manus to Inspire")
    parser.add_argument("--left_ip", type=str, default="192.168.123.210",
                        help="Left Inspire hand IP")
    parser.add_argument("--right_ip", type=str, default="192.168.123.211",
                        help="Right Inspire hand IP")
    parser.add_argument("--port", type=int, default=9763,
                        help="Xsens UDP port")
    parser.add_argument("--no_left", action="store_true",
                        help="Disable left hand")
    parser.add_argument("--no_right", action="store_true",
                        help="Disable right hand")
    parser.add_argument("--calibrate", action="store_true",
                        help="Run calibration on startup")
    parser.add_argument("--dry_run", action="store_true",
                        help="Don't send to hands, just print angles")
    args = parser.parse_args()
    
    print("=" * 60)
    print("INSPIRE HAND STREAMER - Manus Glove to Inspire Hand")
    print("=" * 60)
    
    # Initialize streamer
    if args.dry_run:
        print("[DRY RUN] Not connecting to Inspire hands")
        streamer = InspireHandStreamer(
            left_hand_ip=args.left_ip,
            right_hand_ip=args.right_ip,
            xsens_port=args.port,
            enable_left=False,
            enable_right=False
        )
    else:
        streamer = InspireHandStreamer(
            left_hand_ip=args.left_ip,
            right_hand_ip=args.right_ip,
            xsens_port=args.port,
            enable_left=not args.no_left,
            enable_right=not args.no_right
        )
    
    # UDP socket for Xsens data
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('0.0.0.0', args.port))
    sock.settimeout(1.0)
    
    print(f"Listening for Xsens/Manus data on port {args.port}...")
    print("Press Ctrl+C to stop")
    print()
    
    # Calibration
    if args.calibrate:
        print("CALIBRATION: Hold your hands OPEN (T-pose) and press Enter...")
        input()
        try:
            data, _ = sock.recvfrom(4096)
            decoded = decode_xsens_packet(data)
            if decoded:
                finger_data = get_finger_data_by_name(decoded)
                streamer.calibrate(finger_data)
                print("Calibration complete!")
        except socket.timeout:
            print("No data received for calibration")
    
    # Main loop
    frame_count = 0
    try:
        while True:
            try:
                data, _ = sock.recvfrom(4096)
                decoded = decode_xsens_packet(data)
                
                if decoded:
                    finger_data = get_finger_data_by_name(decoded)
                    
                    # Process and send to hands
                    left_angles, right_angles = streamer.process_finger_data(finger_data)
                    
                    # Print status every 30 frames
                    if frame_count % 30 == 0:
                        print(f"\rFrame {frame_count}: ", end="")
                        if left_angles is not None:
                            print(f"L=[{','.join(f'{a:4d}' for a in left_angles)}] ", end="")
                        if right_angles is not None:
                            print(f"R=[{','.join(f'{a:4d}' for a in right_angles)}]", end="")
                        print("   ", end="", flush=True)
                    
                    frame_count += 1
                    
            except socket.timeout:
                continue
                
    except KeyboardInterrupt:
        print("\n\nStopping...")
    finally:
        streamer.open_hands()
        time.sleep(0.3)
        streamer.stop()
        sock.close()
        print("Done.")


if __name__ == "__main__":
    main()

