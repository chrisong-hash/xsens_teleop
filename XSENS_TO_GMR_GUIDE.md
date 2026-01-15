# Xsens to Unitree G1 Teleoperation via GMR - Implementation Guide

## Overview

This guide details the implementation of real-time teleoperation from Xsens motion capture system to Unitree G1 robot using GMR (General Motion Retargeting) as the bridge. The architecture follows Option 1: **Xsens ROS Driver → Custom Converter → GMR → Unitree ROS2**.

### Architecture Flow

```
Windows Machine (Xsens)          Linux Machine (G1 Control)
┌─────────────────────┐          ┌──────────────────────────┐
│  Xsens Hardware     │          │  ROS2 Node:              │
│  (MTw Awinda/MVN)    │          │  xsens_to_gmr_bridge.py  │
│                      │          │                          │
│  Xsens ROS Driver    │  ──────> │  Subscribes to:          │
│  (Publishes topics)  │  Network │  - /xsens/imu/*          │
│                      │          │  - /xsens/segment/*      │
│                      │          │  - /xsens/joint/*        │
└─────────────────────┘          │                          │
                                 │  Converts to GMR format  │
                                 │  Calls GMR.retarget()    │
                                 │                          │
                                 │  Publishes to:           │
                                 │  - /api/sport/request     │
                                 │  - /lowcmd                │
                                 │                          │
                                 │  ──────> Unitree G1      │
                                 └──────────────────────────┘
```

## Prerequisites

### Windows Machine (Xsens Side)

1. **Hardware:**
   - Xsens motion capture system (MTw Awinda, MVN, or similar)
   - All sensors calibrated and connected

2. **Software:**
   - Xsens MVN Analyze or MVN Animate (for calibration)
   - Xsens ROS Driver installed and configured
   - ROS (ROS1 Melodic/Noetic or ROS2 Foxy/Humble) - check Xsens driver compatibility
   - Network connectivity to Linux machine

3. **ROS Setup:**
   ```bash
   # Verify Xsens ROS driver is installed
   rospack find xsens_driver  # or ros2 pkg list | grep xsens
   ```

### Linux Machine (G1 Control Side)

1. **Hardware:**
   - Unitree G1 robot connected and powered
   - Network connection to Windows machine

2. **Software:**
   - ROS2 (Foxy/Humble/Galactic) installed
   - GMR repository cloned and installed
   - Unitree ROS2 package installed
   - Python 3.8+ with required dependencies

3. **Dependencies:**
   ```bash
   # Install GMR
   cd ~/path/to/GMR
   pip install -e .
   
   # Install Unitree ROS2 (if not already installed)
   # Follow: https://github.com/unitreerobotics/unitree_ros2
   
   # Python packages
   pip install numpy scipy mujoco mink
   ```

## Step 1: Configure Xsens ROS Driver on Windows

### 1.1 Install Xsens ROS Driver

Refer to Xsens documentation for ROS driver installation. Common locations:
- ROS1: `xsens_driver` package
- ROS2: `xsens_mti_driver` or similar

### 1.2 Configure Xsens to Publish Full-Body Data

The Xsens ROS driver typically publishes:
- **IMU data**: `/imu/data` (sensor_msgs/Imu)
- **Segment orientations**: `/xsens/segment_<name>/orientation` (geometry_msgs/QuaternionStamped)
- **Joint angles**: `/xsens/joint_<name>/angle` (sensor_msgs/JointState)
- **Full body pose**: `/xsens/full_body` (if available)

**Configuration file example** (`xsens_config.yaml`):
```yaml
xsens_driver:
  frame_id: "xsens"
  publish_imu: true
  publish_segments: true
  publish_joints: true
  segments:
    - Pelvis
    - L5
    - T12
    - T8
    - Neck
    - Head
    - LeftShoulder
    - LeftUpperArm
    - LeftForeArm
    - LeftHand
    - RightShoulder
    - RightUpperArm
    - RightForeArm
    - RightHand
    - LeftUpperLeg
    - LeftLowerLeg
    - LeftFoot
    - LeftToeBase
    - RightUpperLeg
    - RightLowerLeg
    - RightFoot
    - RightToeBase
```

### 1.3 Launch Xsens ROS Driver

```bash
# ROS1
roslaunch xsens_driver xsens_driver.launch

# ROS2
ros2 launch xsens_mti_driver xsens_driver.launch.py
```

### 1.4 Verify Topics are Publishing

```bash
# ROS1
rostopic list | grep xsens
rostopic echo /xsens/segment_Pelvis/orientation

# ROS2
ros2 topic list | grep xsens
ros2 topic echo /xsens/segment_Pelvis/orientation
```

## Step 2: Network Configuration

### 2.1 Windows Machine Setup

1. **Find Windows IP address:**
   ```cmd
   ipconfig
   # Note the IPv4 address (e.g., 192.168.1.100)
   ```

2. **Configure ROS Master (ROS1) or ROS_DOMAIN_ID (ROS2):**
   ```cmd
   # ROS1 - Set ROS_MASTER_URI
   set ROS_MASTER_URI=http://<WINDOWS_IP>:11311
   
   # ROS2 - Set ROS_DOMAIN_ID (same on both machines)
   set ROS_DOMAIN_ID=0
   ```

3. **Firewall Configuration:**
   - Allow ROS ports (11311 for ROS1, various for ROS2)
   - Allow Xsens streaming ports if using direct streaming

### 2.2 Linux Machine Setup

1. **Configure ROS to connect to Windows:**
   ```bash
   # ROS1
   export ROS_MASTER_URI=http://<WINDOWS_IP>:11311
   export ROS_IP=<LINUX_IP>
   
   # ROS2
   export ROS_DOMAIN_ID=0  # Must match Windows
   ```

2. **Test Connectivity:**
   ```bash
   # ROS1
   rostopic list  # Should see Xsens topics
   
   # ROS2
   ros2 topic list  # Should see Xsens topics
   ```

## Step 3: Create Xsens to GMR Bridge Node

### 3.1 Project Structure

```
~/CodeSpace/xsens_teleop/
├── XSENS_TO_GMR_GUIDE.md
├── src/
│   └── xsens_gmr_bridge/
│       ├── __init__.py
│       ├── xsens_to_gmr_bridge.py
│       ├── body_mapping.py
│       └── config/
│           └── xsens_to_gmr_mapping.yaml
├── scripts/
│   └── launch_xsens_teleop.sh
└── requirements.txt
```

### 3.2 Body Name Mapping

GMR expects specific body part names. Create mapping from Xsens segments to GMR names:

**Body Mapping Reference** (`body_mapping.py`):
```python
"""
Mapping from Xsens segment names to GMR expected body names.
Based on GMR's OptiTrack implementation which uses:
- Hips, Spine, Spine1, Neck, Head
- LeftShoulder, LeftArm, LeftForeArm, LeftHand
- RightShoulder, RightArm, RightForeArm, RightHand
- LeftUpLeg, LeftLeg, LeftFoot, LeftToeBase
- RightUpLeg, RightLeg, RightFoot, RightToeBase
"""

XSENS_TO_GMR_MAPPING = {
    # Core body
    "Pelvis": "Hips",
    "L5": "Spine",
    "T12": "Spine1",  # May need adjustment based on Xsens model
    "T8": "Neck",     # May need adjustment
    "Neck": "Neck",
    "Head": "Head",
    
    # Left arm
    "LeftShoulder": "LeftShoulder",
    "LeftUpperArm": "LeftArm",
    "LeftForeArm": "LeftForeArm",
    "LeftHand": "LeftHand",
    
    # Right arm
    "RightShoulder": "RightShoulder",
    "RightUpperArm": "RightArm",
    "RightForeArm": "RightForeArm",
    "RightHand": "RightHand",
    
    # Left leg
    "LeftUpperLeg": "LeftUpLeg",
    "LeftLowerLeg": "LeftLeg",
    "LeftFoot": "LeftFoot",
    "LeftToeBase": "LeftToeBase",
    
    # Right leg
    "RightUpperLeg": "RightUpLeg",
    "RightLowerLeg": "RightLeg",
    "RightFoot": "RightFoot",
    "RightToeBase": "RightToeBase",
}

# Required GMR body parts (must be present in frame)
REQUIRED_GMR_BODIES = [
    "Hips", "Spine", "Spine1", "Neck", "Head",
    "LeftShoulder", "LeftArm", "LeftForeArm", "LeftHand",
    "RightShoulder", "RightArm", "RightForeArm", "RightHand",
    "LeftUpLeg", "LeftLeg", "LeftFoot", "LeftToeBase",
    "RightUpLeg", "RightLeg", "RightFoot", "RightToeBase"
]
```

### 3.3 Main Bridge Node Implementation

**Key Implementation Details:**

1. **Subscribe to Xsens Topics:**
   - Segment orientations (quaternions)
   - Segment positions (if available)
   - Or joint angles (if using joint-based approach)

2. **Convert to GMR Format:**
   - Dictionary with body names as keys
   - Values: `[position_array, quaternion_array]`
   - Position: `[x, y, z]` in meters
   - Quaternion: `[w, x, y, z]` format (scalar first)

3. **Call GMR Retarget:**
   - Initialize GMR with `src_human="fbx"` (same as OptiTrack)
   - Call `retarget.retarget(frame_dict)` for each frame
   - Get output: `qpos = [root_pos(3), root_rot(4), dof_pos(N)]`

4. **Publish to Unitree:**
   - Convert GMR output to Unitree ROS2 messages
   - Publish to `/api/sport/request` or `/lowcmd`

### 3.4 Coordinate System Considerations

**Important Transformations:**

1. **Quaternion Format:**
   - Xsens may use `[x, y, z, w]` (vector first)
   - GMR expects `[w, x, y, z]` (scalar first)
   - Conversion: `quat_gmr = [quat_xsens[3], quat_xsens[0], quat_xsens[1], quat_xsens[2]]`

2. **Coordinate Frame:**
   - Xsens: Typically Y-up, Z-forward
   - GMR: May use different convention
   - May need rotation matrix transformation

3. **Position Scaling:**
   - Xsens positions may be in different units (mm vs m)
   - Ensure positions are in meters for GMR

### 3.5 Code Template Structure

```python
#!/usr/bin/env python3
"""
Xsens to GMR Bridge Node
Subscribes to Xsens ROS topics and converts to GMR format for retargeting.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import QuaternionStamped, PoseStamped
from sensor_msgs.msg import Imu, JointState
import numpy as np
from general_motion_retargeting import GeneralMotionRetargeting as GMR
from unitree_api.msg import Request  # Unitree ROS2 message
from unitree_go.msg import LowCmd     # Unitree low-level command

class XsensGMRBridge(Node):
    def __init__(self):
        super().__init__('xsens_gmr_bridge')
        
        # Initialize GMR
        self.retarget = GMR(
            src_human="fbx",  # Same format as OptiTrack
            tgt_robot="unitree_g1",
            actual_human_height=1.6,  # Adjust based on user
        )
        
        # Storage for current frame data
        self.current_frame = {}
        self.frame_lock = threading.Lock()
        
        # Subscribe to Xsens topics
        self.setup_xsens_subscribers()
        
        # Publishers for Unitree
        self.setup_unitree_publishers()
        
        # Timer for retargeting loop
        self.timer = self.create_timer(0.01, self.retarget_loop)  # 100 Hz
        
    def setup_xsens_subscribers(self):
        """Subscribe to all Xsens segment topics"""
        # Example: Subscribe to each segment's orientation
        segments = ["Pelvis", "L5", "T12", "T8", "Neck", "Head",
                   "LeftShoulder", "LeftUpperArm", "LeftForeArm", "LeftHand",
                   "RightShoulder", "RightUpperArm", "RightForeArm", "RightHand",
                   "LeftUpperLeg", "LeftLowerLeg", "LeftFoot", "LeftToeBase",
                   "RightUpperLeg", "RightLowerLeg", "RightFoot", "RightToeBase"]
        
        for segment in segments:
            topic = f"/xsens/segment_{segment}/orientation"
            self.create_subscription(
                QuaternionStamped,
                topic,
                lambda msg, seg=segment: self.xsens_orientation_callback(msg, seg),
                10
            )
    
    def xsens_orientation_callback(self, msg, segment_name):
        """Process Xsens orientation data"""
        # Convert Xsens quaternion to GMR format
        # Implementation details in next section
        
    def convert_to_gmr_frame(self):
        """Convert collected Xsens data to GMR frame format"""
        # Implementation: Map Xsens segments to GMR body names
        # Format: {body_name: [position, quaternion]}
        
    def retarget_loop(self):
        """Main retargeting loop"""
        # Get current frame
        # Call GMR retarget
        # Publish to Unitree
        
    def setup_unitree_publishers(self):
        """Setup publishers for Unitree control"""
        # Publisher for sport mode or low-level commands
```

## Step 4: Implementation Details

### 4.1 Quaternion Conversion

```python
def xsens_quat_to_gmr(self, quat_xsens):
    """
    Convert Xsens quaternion to GMR format.
    Xsens: [x, y, z, w] or [w, x, y, z] - check your driver
    GMR: [w, x, y, z] (scalar first)
    """
    # If Xsens uses [x, y, z, w]
    if len(quat_xsens) == 4:
        return [quat_xsens[3], quat_xsens[0], quat_xsens[1], quat_xsens[2]]
    # If already [w, x, y, z]
    return quat_xsens
```

### 4.2 Position Extraction

```python
def get_segment_position(self, segment_name):
    """
    Get segment position from Xsens.
    May need to subscribe to position topics or compute from IMU data.
    """
    # Option 1: If Xsens publishes positions directly
    # Option 2: Compute from IMU data and segment hierarchy
    # Option 3: Use root position + relative offsets
    pass
```

### 4.3 Frame Assembly

```python
def assemble_gmr_frame(self):
    """
    Assemble complete frame in GMR format.
    Returns: dict with GMR body names as keys
    """
    frame = {}
    
    for xsens_seg, gmr_body in XSENS_TO_GMR_MAPPING.items():
        if xsens_seg in self.current_frame:
            pos = self.current_frame[xsens_seg]['position']
            quat = self.xsens_quat_to_gmr(
                self.current_frame[xsens_seg]['quaternion']
            )
            frame[gmr_body] = [np.array(pos), np.array(quat)]
    
    # Verify all required bodies are present
    missing = set(REQUIRED_GMR_BODIES) - set(frame.keys())
    if missing:
        self.get_logger().warn(f"Missing bodies: {missing}")
        return None
    
    return frame
```

### 4.4 GMR Retargeting Call

```python
def retarget_loop(self):
    """Main retargeting loop - called at fixed rate"""
    with self.frame_lock:
        frame = self.assemble_gmr_frame()
    
    if frame is None:
        return  # Skip this frame
    
    try:
        # Call GMR retarget
        qpos = self.retarget.retarget(frame)
        
        # qpos format: [root_pos(3), root_rot(4), dof_pos(N)]
        root_pos = qpos[:3]
        root_rot = qpos[3:7]  # [w, x, y, z]
        dof_pos = qpos[7:]    # Joint angles
        
        # Publish to Unitree
        self.publish_to_unitree(root_pos, root_rot, dof_pos)
        
    except Exception as e:
        self.get_logger().error(f"Retargeting error: {e}")
```

### 4.5 Unitree Command Publishing

```python
def publish_to_unitree(self, root_pos, root_rot, dof_pos):
    """
    Convert GMR output to Unitree commands.
    Choose between sport mode or low-level control.
    """
    # Option 1: Low-level joint control
    low_cmd = LowCmd()
    # Set motor commands based on dof_pos
    # See unitree_ros2 documentation for LowCmd structure
    
    # Option 2: Sport mode control
    # Use SportClient to create Request messages
    # See unitree_ros2 examples
```

## Step 5: Testing and Validation

### 5.1 Test Xsens Data Reception

```bash
# On Linux machine, verify Xsens topics are visible
ros2 topic list | grep xsens

# Monitor a specific topic
ros2 topic echo /xsens/segment_Pelvis/orientation
```

### 5.2 Test Bridge Node (Without Robot)

1. **Run bridge node:**
   ```bash
   python3 src/xsens_gmr_bridge/xsens_to_gmr_bridge.py
   ```

2. **Verify frame assembly:**
   - Check logs for missing bodies
   - Verify quaternion format
   - Check frame rate

3. **Test GMR retargeting:**
   - Use RobotMotionViewer to visualize retargeted motion
   - Verify output looks reasonable

### 5.3 Test with Robot (Simulation First)

1. **Use Unitree simulation:**
   - Test in simulation before real robot
   - Verify commands are correct format

2. **Gradual testing:**
   - Start with limited motion range
   - Test individual body parts
   - Gradually increase complexity

### 5.4 Safety Considerations

1. **Joint Limits:**
   - Implement joint limit checking
   - Clamp GMR output to safe ranges

2. **Velocity Limits:**
   - Limit joint velocities
   - Smooth transitions between frames

3. **Emergency Stop:**
   - Implement emergency stop mechanism
   - Monitor for anomalies

## Step 6: Troubleshooting

### Common Issues

1. **Missing Topics:**
   - Verify Xsens driver is running
   - Check topic names match configuration
   - Verify network connectivity

2. **Incomplete Frames:**
   - Some Xsens segments may not be tracked
   - Implement interpolation or use last known value
   - Check Xsens calibration

3. **Coordinate System Mismatch:**
   - Robot moves in wrong direction
   - Apply coordinate frame transformation
   - Check quaternion conventions

4. **Low Frame Rate:**
   - Optimize retargeting loop
   - Reduce GMR solver iterations if needed
   - Check network latency

5. **Unstable Motion:**
   - Add smoothing/filtering
   - Check for dropped frames
   - Verify Xsens data quality

## Step 7: Performance Optimization

### 7.1 Frame Rate Targets

- **Xsens:** Typically 60-120 Hz
- **GMR Retargeting:** 30-60 Hz (CPU dependent)
- **Unitree Control:** 100-1000 Hz (depending on mode)

### 7.2 Optimization Strategies

1. **Multi-threading:**
   - Separate thread for Xsens data collection
   - Separate thread for retargeting
   - Separate thread for Unitree publishing

2. **Frame Buffering:**
   - Use queue for frame processing
   - Drop old frames if queue full

3. **Selective Retargeting:**
   - Only retarget when new frame available
   - Skip frames if processing too slow

## Step 8: Next Steps

1. **Implement the bridge node** following the template above
2. **Test with visualization** using GMR's RobotMotionViewer
3. **Validate mapping** by comparing expected vs actual motion
4. **Tune parameters** (human height, offsets, etc.)
5. **Test with robot** in safe environment
6. **Iterate and improve** based on results

## References

- [GMR Repository](https://github.com/YanjieZe/GMR)
- [Unitree ROS2](https://github.com/unitreerobotics/unitree_ros2)
- [Xsens ROS Documentation](https://base.movella.com/s/article/Streaming-Xsens-data-into-ROS)
- GMR OptiTrack implementation: `GMR/scripts/optitrack_to_robot.py`
- GMR NatNetClient: `GMR/general_motion_retargeting/optitrack_vendor/NatNetClient.py`

## Notes

- The exact Xsens topic names and message types depend on your specific Xsens ROS driver version
- Body name mapping may need adjustment based on your Xsens model configuration
- Coordinate transformations may be required depending on Xsens and GMR conventions
- Start with visualization before connecting to real robot
- Always test in simulation first if available


