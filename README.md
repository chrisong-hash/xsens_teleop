# Xsens to Unitree G1 Teleoperation via GMR

Real-time teleoperation from Xsens motion capture system to Unitree G1 robot using GMR (General Motion Retargeting) as the bridge.

## Project Structure

```
xsens_teleop/
├── XSENS_TO_GMR_GUIDE.md      # Detailed implementation guide
├── README.md                   # This file
├── requirements.txt            # Python dependencies
├── GMR/                        # GMR repository (cloned)
├── src/
│   └── xsens_gmr_bridge/
│       ├── __init__.py
│       ├── xsens_to_gmr_bridge.py  # Main bridge node
│       ├── body_mapping.py         # Xsens to GMR name mapping
│       └── config/
│           └── xsens_to_gmr_mapping.yaml
└── scripts/
    └── launch_xsens_teleop.sh     # Launch script
```

## Prerequisites

1. **GMR installed**: Dependencies should be installed, then install GMR:
   ```bash
   pip install -e GMR/
   ```

2. **ROS2 installed**: ROS2 Humble/Jazzy (or compatible)
   ```bash
   # Ubuntu 22.04
   sudo apt install ros-humble-desktop
   ```

3. **Network setup**: Configure ROS2 to connect to Windows machine running Xsens
   ```bash
   export ROS_DOMAIN_ID=0  # Must match Windows machine
   ```

## Installation

1. **Install GMR** (if not already done):
   ```bash
   cd GMR/
   pip install -e .
   ```

2. **Install ROS2 Python packages**:
   ```bash
   pip install rclpy
   ```

## Usage

### Basic Usage

```bash
# Source ROS2
source /opt/ros/humble/setup.bash

# Run the bridge node
python3 src/xsens_gmr_bridge/xsens_to_gmr_bridge.py
```

### With Launch Script

```bash
./scripts/launch_xsens_teleop.sh
```

### With Parameters

```bash
python3 src/xsens_gmr_bridge/xsens_to_gmr_bridge.py \
    --ros-args \
    -p robot_type:=unitree_g1 \
    -p human_height:=1.6 \
    -p retarget_rate:=100.0 \
    -p use_viewer:=true \
    -p xsens_frame_prefix:=/xsens
```

## Parameters

- `robot_type`: Target robot type (default: `unitree_g1`)
- `human_height`: Actual human height in meters (default: `1.6`)
- `retarget_rate`: Retargeting frequency in Hz (default: `100.0`)
- `use_viewer`: Enable MuJoCo viewer for visualization (default: `false`)
- `xsens_frame_prefix`: ROS topic prefix for Xsens data (default: `/xsens`)

## Xsens Topic Names

The bridge subscribes to Xsens topics in the following format:
- Orientation: `/xsens/segment_<name>/orientation` (QuaternionStamped)
- Position/Pose: `/xsens/segment_<name>/pose` (PoseStamped)

Supported segments:
- Pelvis, L5, T12, T8, Neck, Head
- LeftShoulder, LeftUpperArm, LeftForeArm, LeftHand
- RightShoulder, RightUpperArm, RightForeArm, RightHand
- LeftUpperLeg, LeftLowerLeg, LeftFoot, LeftToeBase
- RightUpperLeg, RightLowerLeg, RightFoot, RightToeBase

## Next Steps

1. **Test Xsens data reception**: Verify topics are visible
   ```bash
   ros2 topic list | grep xsens
   ros2 topic echo /xsens/segment_Pelvis/orientation
   ```

2. **Test bridge node**: Run without robot first
   ```bash
   python3 src/xsens_gmr_bridge/xsens_to_gmr_bridge.py -p use_viewer:=true
   ```

3. **Implement Unitree publishing**: Add Unitree ROS2 message publishers (see TODO in code)

4. **Tune parameters**: Adjust human height, offsets, and retargeting rate

## Troubleshooting

- **Missing topics**: Verify Xsens ROS driver is running and topics match expected names
- **Incomplete frames**: Some segments may not be tracked; check Xsens calibration
- **Coordinate mismatch**: May need to adjust quaternion format or coordinate frame transformations

See `XSENS_TO_GMR_GUIDE.md` for detailed troubleshooting and implementation notes.

