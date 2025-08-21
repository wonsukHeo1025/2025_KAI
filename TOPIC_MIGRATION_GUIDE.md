# ROS2 Topic Migration Guide - Planning & Control Integration

## 📌 Executive Summary

### 주요 변경사항
1. **토픽명 통일**: Perception의 `/cone/` 체계로 표준화
2. **메시지 타입 통일**: `ModifiedFloat32MultiArray` → `TrackedConeArray` 
3. **IMU/GPS 융합**: 자체 계산 로직 → `/odometry/filtered` 활용
4. **Control 인터페이스**: Planning-Control 브릿지 노드 구현 필요

### 현재 Perception 토픽 (사용 가능)
```
/cone/fused              [TrackedConeArray] - 융합된 콘 데이터
/cone/fused/ukf          [TrackedConeArray] - UKF 추적된 융합 콘
/cone/lidar              [TrackedConeArray] - LiDAR 콘 데이터  
/cone/lidar/ukf          [TrackedConeArray] - UKF 추적된 LiDAR 콘
/odometry/filtered       [Odometry]         - EKF 융합 오도메트리
/ublox_gps_node/fix      [NavSatFix]        - RTK-GPS (변경 없음)
```

---

## 🔧 Pipeline A - GPS 기반 분류 + Python 경로 생성

### 1. gps_global_planner 패키지

#### ❌ cone_roi_publisher.py (사용 중지)
**위치**: `/home/user1/ROS2_Workspace/KAI_ws/src/Planning/gps_global_planner/scripts/cone_roi_publisher.py`
- **이유**: `/sorted_cones_time` 토픽 생성 불필요 (Perception에서 직접 제공)
- **조치**: 실행하지 않음

#### ⚠️ global_yaw_estimator_node.py (Deprecated 표시)
**위치**: `/home/user1/ROS2_Workspace/KAI_ws/src/Planning/gps_global_planner/scripts/global_yaw_estimator_node.py`
```python
# Line 1-3에 추가
#!/usr/bin/env python3
# DEPRECATED: Use /odometry/filtered from Perception instead
# This node is kept for backward compatibility only
```

#### ✅ vehicle_tf_broadcaster.cpp (옵션 추가)
**위치**: `/home/user1/ROS2_Workspace/KAI_ws/src/Planning/gps_global_planner/src/vehicle_tf_broadcaster.cpp`
```cpp
// Line 40-45 (기존 구독자 부분에 추가)
// Option 1: Use odometry (recommended)
odometry_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    "/odometry/filtered", 10,
    std::bind(&VehicleTFBroadcaster::cbOdometry, this, _1));

// Option 2: Legacy GPS + Yaw (deprecated)
// xy_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(...
```

### 2. reference_path_classifier 패키지

#### ✅ classify_cones_by_side.cpp 수정
**위치**: `/home/user1/ROS2_Workspace/KAI_ws/src/Planning/reference_path_classifier/src/classify_cones_by_side.cpp`

```cpp
// Line 15-16 (include 수정)
// Before:
#include "custom_interface/msg/modified_float32_multi_array.hpp"
// After:
#include "custom_interface/msg/tracked_cone_array.hpp"

// Line 65-70 (구독자 수정)
// Before:
sub_cone_ = create_subscription<custom_interface::msg::ModifiedFloat32MultiArray>(
    "/sorted_cones_time", 10,
// After:
sub_cone_ = create_subscription<custom_interface::msg::TrackedConeArray>(
    "/cone/lidar", 10,

// Line 140-160 (콜백 함수 수정)
// Before:
void cbCone(const custom_interface::msg::ModifiedFloat32MultiArray::SharedPtr msg) {
    const auto& data = msg->data;
    int n_cones = data.size() / 3;
    for (int i = 0; i < n_cones; i++) {
        float x = data[i * 3];
        float y = data[i * 3 + 1];
        float z = data[i * 3 + 2];
// After:
void cbCone(const custom_interface::msg::TrackedConeArray::SharedPtr msg) {
    for (const auto& cone : msg->cones) {
        float x = cone.position.x;
        float y = cone.position.y;
        float z = cone.position.z;
```

#### ✅ classify_cones_by_side.py 수정 (Python 버전)
**위치**: `/home/user1/ROS2_Workspace/KAI_ws/src/Planning/reference_path_classifier/scripts/classify_cones_by_side.py`

```python
# Line 24 (import 수정)
# Before:
from custom_interface.msg import ModifiedFloat32MultiArray
# After:
from custom_interface.msg import TrackedConeArray

# Line 38-40 (구독자 수정)  
# Before:
self.create_subscription(
    ModifiedFloat32MultiArray, "/sorted_cones_time", self.cb_cones, 10)
# After:
self.create_subscription(
    TrackedConeArray, "/cone/lidar", self.cb_cones, 10)

# Line 80-90 (콜백 함수 수정)
# Before:
def cb_cones(self, msg: ModifiedFloat32MultiArray):
    data = msg.data
    n_cones = len(data) // 3
    for i in range(n_cones):
        x = data[i * 3]
        y = data[i * 3 + 1]
        z = data[i * 3 + 2]
# After:
def cb_cones(self, msg: TrackedConeArray):
    for cone in msg.cones:
        x = cone.position.x
        y = cone.position.y
        z = cone.position.z
```

### 3. cones_no_color 패키지

#### ✅ visualize_cones.py 수정
**위치**: `/home/user1/ROS2_Workspace/KAI_ws/src/Planning/cones_no_color/scripts/visualize_cones.py`

```python
# Line 16 (import 수정)
# Before:
from custom_interface.msg import ModifiedFloat32MultiArray
# After:
from custom_interface.msg import TrackedConeArray

# Line 25 (파라미터 수정)
# Before:
self.declare_parameter('topic_name', '/sorted_cones_time')
# After:
self.declare_parameter('topic_name', '/cone/lidar')

# Line 44-45 (구독자 수정)
# Before:
ModifiedFloat32MultiArray,
# After:
TrackedConeArray,

# Line 54-60 (콜백 함수 수정)
# Before:
def cb_cones(self, msg: ModifiedFloat32MultiArray) -> None:
    data = msg.data
    n_cones = len(data) // 3
    for i in range(n_cones):
        x = data[i * 3]
        y = data[i * 3 + 1]
# After:
def cb_cones(self, msg: TrackedConeArray) -> None:
    for cone in msg.cones:
        x = cone.position.x
        y = cone.position.y
```

---

## 🔧 Pipeline B - C++ 통합 고성능 파이프라인

### cone_labeling_yb 패키지

#### ✅ cone_classifier.cpp 수정
**위치**: `/home/user1/ROS2_Workspace/KAI_ws/src/Planning/cone_labeling_yb/src/cone_classifier.cpp`

```cpp
// Line 85-90 (구독자 토픽명 수정)
// Before:
sub_sorted_ = create_subscription<TrackedConeArray>(
    "/sorted_cones_time_ukf", rclcpp::SystemDefaultsQoS(),
// After:
sub_sorted_ = create_subscription<TrackedConeArray>(
    "/cone/lidar/ukf", rclcpp::SystemDefaultsQoS(),

// Line 92-95 (구독자 토픽명 수정)
// Before:
sub_fused_ = create_subscription<ModifiedFloat32MultiArray>(
    "/fused_sorted_cones", rclcpp::SystemDefaultsQoS(),
// After:  
sub_fused_ = create_subscription<TrackedConeArray>(
    "/cone/fused", rclcpp::SystemDefaultsQoS(),

// Line 200-210 (콜백 함수 타입 수정)
// Before:
void fusedCallback(const ModifiedFloat32MultiArray::SharedPtr msg) {
    int n_red = msg->data.size() / 4;
    for (int i = 0; i < n_red; i++) {
        if (msg->data[i * 4 + 3] == 1) {  // red cone
// After:
void fusedCallback(const TrackedConeArray::SharedPtr msg) {
    int n_red = 0;
    for (const auto& cone : msg->cones) {
        if (cone.color == 1) {  // red cone (color enum 확인 필요)
            n_red++;
```

---

## 🔧 Pipeline C - Potential Field 기반

### cone_labeling_k 패키지

#### ✅ potential_field.py 수정
**위치**: `/home/user1/ROS2_Workspace/KAI_ws/src/Planning/cone_labeling_k/cone_labeling_k/potential_field.py`

```python
# Line 73-75 (구독자 수정)
# Before:
self.red_sub = self.create_subscription(
    ModifiedFloat32MultiArray,
    '/fused_sorted_cones',
# After:
self.red_sub = self.create_subscription(
    TrackedConeArray,
    '/cone/fused',

# Line 140-150 (콜백 함수 수정)
# Before:
def red_callback(self, msg: ModifiedFloat32MultiArray):
    data = msg.data
    n_cones = len(data) // 4
    for i in range(n_cones):
        x = data[i * 4]
        y = data[i * 4 + 1]
        z = data[i * 4 + 2]
        color = data[i * 4 + 3]
# After:
def red_callback(self, msg: TrackedConeArray):
    for cone in msg.cones:
        x = cone.position.x
        y = cone.position.y
        z = cone.position.z
        color = cone.color  # color enum 확인 필요

# Line 524 (출력 메시지 타입 유지 또는 변경 - 선택사항)
# 현재는 ModifiedFloat32MultiArray로 출력 중
# Control과 협의 후 TrackedConeArray로 변경 가능
```

---

## 🌉 Control Interface Bridge

### 필요한 브릿지 노드 구현

#### 1. speed_profile_to_rpm_bridge.py (신규 생성)
**위치**: `/home/user1/ROS2_Workspace/KAI_ws/src/Control/planning_control_bridge/scripts/speed_profile_to_rpm_bridge.py`

```python
#!/usr/bin/env python3
"""
Speed Profile to RPM Bridge Node
Converts Planning speed profile to Control RPM commands
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, Int32
from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import PoseStamped
import math

class SpeedProfileToRPMBridge(Node):
    def __init__(self):
        super().__init__('speed_profile_to_rpm_bridge')
        
        # Vehicle parameters
        self.declare_parameter('wheel_radius', 0.235)  # m
        self.declare_parameter('gear_ratio', 4.60)
        self.declare_parameter('look_ahead_distance', 2.0)  # m
        
        self.wheel_radius = self.get_parameter('wheel_radius').value
        self.gear_ratio = self.get_parameter('gear_ratio').value
        self.look_ahead = self.get_parameter('look_ahead_distance').value
        
        # Data storage
        self.path = None
        self.speed_profile = None
        self.current_pose = None
        
        # Subscribers
        self.create_subscription(Path, '/local_planned_path', 
                                self.path_callback, 10)
        self.create_subscription(Float32MultiArray, '/desired_speed_profile', 
                                self.speed_callback, 10)
        self.create_subscription(Odometry, '/odometry/filtered', 
                                self.odometry_callback, 10)
        
        # Publisher
        self.rpm_pub = self.create_publisher(Int32, '/target_rpm_auto', 10)
        
        # Timer (20Hz)
        self.create_timer(0.05, self.timer_callback)
        
        self.get_logger().info(f'Bridge started: wheel_r={self.wheel_radius}, gear={self.gear_ratio}')
    
    def path_callback(self, msg):
        self.path = msg
    
    def speed_callback(self, msg):
        self.speed_profile = msg.data
    
    def odometry_callback(self, msg):
        # Extract pose from odometry
        self.current_pose = PoseStamped()
        self.current_pose.pose = msg.pose.pose
        self.current_pose.header = msg.header
    
    def find_closest_point(self):
        """Find closest path point index to current position"""
        if not self.path or not self.current_pose:
            return -1
            
        min_dist = float('inf')
        closest_idx = 0
        
        for i, pose in enumerate(self.path.poses):
            dx = pose.pose.position.x - self.current_pose.pose.position.x
            dy = pose.pose.position.y - self.current_pose.pose.position.y
            dist = math.sqrt(dx*dx + dy*dy)
            
            if dist < min_dist:
                min_dist = dist
                closest_idx = i
        
        return closest_idx
    
    def find_lookahead_point(self, start_idx):
        """Find point at look-ahead distance"""
        if not self.path:
            return start_idx
            
        accumulated_dist = 0.0
        
        for i in range(start_idx, len(self.path.poses) - 1):
            dx = self.path.poses[i+1].pose.position.x - self.path.poses[i].pose.position.x
            dy = self.path.poses[i+1].pose.position.y - self.path.poses[i].pose.position.y
            segment_dist = math.sqrt(dx*dx + dy*dy)
            accumulated_dist += segment_dist
            
            if accumulated_dist >= self.look_ahead:
                return i + 1
        
        return len(self.path.poses) - 1
    
    def speed_to_rpm(self, speed_mps):
        """Convert m/s to RPM"""
        if speed_mps <= 0:
            return 0
        
        # Wheel rotation speed (rev/s)
        wheel_rps = speed_mps / (2 * math.pi * self.wheel_radius)
        # Motor RPM
        rpm = wheel_rps * 60 * self.gear_ratio
        
        return int(min(2000, max(0, rpm)))
    
    def timer_callback(self):
        """Periodic RPM calculation and publish"""
        # Check data availability
        if not self.path or not self.speed_profile:
            return
        
        # Default: use first speed (when no pose available)
        target_speed = self.speed_profile[0] if self.speed_profile else 0.0
        
        # Use look-ahead if pose available
        if self.current_pose:
            closest_idx = self.find_closest_point()
            if closest_idx >= 0:
                lookahead_idx = self.find_lookahead_point(closest_idx)
                
                # Check speed profile bounds
                if lookahead_idx < len(self.speed_profile):
                    target_speed = self.speed_profile[lookahead_idx]
        
        # Convert and publish RPM
        target_rpm = self.speed_to_rpm(target_speed)
        
        msg = Int32()
        msg.data = target_rpm
        self.rpm_pub.publish(msg)
        
        # Debug log (every second)
        if int(self.get_clock().now().nanoseconds / 1e9) % 1 == 0:
            self.get_logger().info(f'Speed: {target_speed:.2f} m/s → RPM: {target_rpm}')

def main(args=None):
    rclpy.init(args=args)
    node = SpeedProfileToRPMBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
```

#### 2. pure_pursuit_controller.py (신규 생성)
**위치**: `/home/user1/ROS2_Workspace/KAI_ws/src/Control/planning_control_bridge/scripts/pure_pursuit_controller.py`

```python
#!/usr/bin/env python3
"""
Pure Pursuit Controller Node
Converts path to steering commands using Pure Pursuit algorithm
"""
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path, Odometry
from std_msgs.msg import Float32, Int32
from geometry_msgs.msg import PoseStamped
import math
import tf2_ros
from tf_transformations import euler_from_quaternion

class PurePursuitController(Node):
    def __init__(self):
        super().__init__('pure_pursuit_controller')
        
        # Vehicle parameters
        self.declare_parameter('wheelbase', 2.8)  # m
        self.declare_parameter('look_ahead_base', 2.0)  # m
        self.declare_parameter('look_ahead_gain', 0.1)
        self.declare_parameter('max_steering_angle', 30.0)  # degrees
        
        self.wheelbase = self.get_parameter('wheelbase').value
        self.look_ahead_base = self.get_parameter('look_ahead_base').value
        self.look_ahead_gain = self.get_parameter('look_ahead_gain').value
        self.max_steering = self.get_parameter('max_steering_angle').value
        
        # Data storage
        self.path = None
        self.current_pose = None
        self.current_speed = 0.0  # m/s
        
        # Subscribers
        self.create_subscription(Path, '/local_planned_path',
                                self.path_callback, 10)
        self.create_subscription(Odometry, '/odometry/filtered',
                                self.odometry_callback, 10)
        self.create_subscription(Int32, '/current_speed',
                                self.speed_callback, 10)
        
        # Publisher
        self.steering_pub = self.create_publisher(Float32, '/steering_command', 10)
        
        # Timer (20Hz)
        self.create_timer(0.05, self.control_loop)
        
        self.get_logger().info(f'Pure Pursuit started: wheelbase={self.wheelbase}m')
    
    def path_callback(self, msg):
        self.path = msg
    
    def odometry_callback(self, msg):
        self.current_pose = msg.pose.pose
        # Also get speed from odometry
        self.current_speed = math.sqrt(
            msg.twist.twist.linear.x**2 + 
            msg.twist.twist.linear.y**2
        )
    
    def speed_callback(self, msg):
        # Convert RPM to m/s (backup speed source)
        rpm = msg.data
        wheel_radius = 0.235  # m
        gear_ratio = 4.60
        self.current_speed = (rpm / (60 * gear_ratio)) * (2 * math.pi * wheel_radius)
    
    def get_current_yaw(self):
        """Extract yaw from current pose quaternion"""
        if not self.current_pose:
            return 0.0
        
        q = self.current_pose.orientation
        _, _, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
        return yaw
    
    def find_lookahead_point(self):
        """Find target point on path at look-ahead distance"""
        if not self.path or not self.current_pose:
            return None
        
        # Dynamic look-ahead distance
        look_ahead_dist = self.look_ahead_base + self.look_ahead_gain * self.current_speed
        
        # Current position
        curr_x = self.current_pose.position.x
        curr_y = self.current_pose.position.y
        
        # Find closest point on path
        min_dist = float('inf')
        closest_idx = 0
        
        for i, pose in enumerate(self.path.poses):
            dx = pose.pose.position.x - curr_x
            dy = pose.pose.position.y - curr_y
            dist = math.sqrt(dx*dx + dy*dy)
            
            if dist < min_dist:
                min_dist = dist
                closest_idx = i
        
        # Find look-ahead point
        accumulated_dist = 0.0
        
        for i in range(closest_idx, len(self.path.poses) - 1):
            dx = self.path.poses[i+1].pose.position.x - self.path.poses[i].pose.position.x
            dy = self.path.poses[i+1].pose.position.y - self.path.poses[i].pose.position.y
            segment_dist = math.sqrt(dx*dx + dy*dy)
            accumulated_dist += segment_dist
            
            if accumulated_dist >= look_ahead_dist:
                return self.path.poses[i+1].pose.position
        
        # Return last point if we reach the end
        return self.path.poses[-1].pose.position if self.path.poses else None
    
    def calculate_steering_angle(self, target_point):
        """Calculate steering angle using Pure Pursuit formula"""
        if not target_point or not self.current_pose:
            return 0.0
        
        # Current position and heading
        curr_x = self.current_pose.position.x
        curr_y = self.current_pose.position.y
        curr_yaw = self.get_current_yaw()
        
        # Target position in vehicle frame
        dx = target_point.x - curr_x
        dy = target_point.y - curr_y
        
        # Transform to vehicle coordinates
        target_x = dx * math.cos(-curr_yaw) - dy * math.sin(-curr_yaw)
        target_y = dx * math.sin(-curr_yaw) + dy * math.cos(-curr_yaw)
        
        # Look-ahead distance
        L = math.sqrt(target_x**2 + target_y**2)
        
        if L < 0.01:  # Too close
            return 0.0
        
        # Pure Pursuit formula
        # steering_angle = atan(2 * wheelbase * sin(alpha) / L)
        # where alpha is the angle to the target point
        alpha = math.atan2(target_y, target_x)
        steering_rad = math.atan2(2 * self.wheelbase * math.sin(alpha), L)
        
        # Convert to degrees and limit
        steering_deg = math.degrees(steering_rad)
        steering_deg = max(-self.max_steering, min(self.max_steering, steering_deg))
        
        return steering_deg
    
    def control_loop(self):
        """Main control loop"""
        if not self.path or not self.current_pose:
            return
        
        # Find look-ahead point
        target_point = self.find_lookahead_point()
        
        if target_point:
            # Calculate steering angle
            steering_angle = self.calculate_steering_angle(target_point)
            
            # Publish steering command
            msg = Float32()
            msg.data = steering_angle
            self.steering_pub.publish(msg)
            
            # Debug log
            if int(self.get_clock().now().nanoseconds / 1e9) % 1 == 0:
                self.get_logger().info(
                    f'Steering: {steering_angle:.1f}°, Speed: {self.current_speed:.2f} m/s'
                )

def main(args=None):
    rclpy.init(args=args)
    node = PurePursuitController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
```

#### 3. Package 설정 파일

##### package.xml
**위치**: `/home/user1/ROS2_Workspace/KAI_ws/src/Control/planning_control_bridge/package.xml`

```xml
<?xml version="1.0"?>
<package format="3">
  <name>planning_control_bridge</name>
  <version>0.1.0</version>
  <description>Bridge nodes for Planning-Control interface</description>
  <maintainer email="kai@example.com">KAI Team</maintainer>
  <license>Apache-2.0</license>

  <exec_depend>rclpy</exec_depend>
  <exec_depend>std_msgs</exec_depend>
  <exec_depend>nav_msgs</exec_depend>
  <exec_depend>geometry_msgs</exec_depend>
  <exec_depend>tf2_ros</exec_depend>
  <exec_depend>tf_transformations</exec_depend>

  <test_depend>ament_python</test_depend>

  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
```

##### setup.py
**위치**: `/home/user1/ROS2_Workspace/KAI_ws/src/Control/planning_control_bridge/setup.py`

```python
from setuptools import setup

package_name = 'planning_control_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='KAI Team',
    maintainer_email='kai@example.com',
    description='Bridge nodes for Planning-Control interface',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'speed_profile_to_rpm = planning_control_bridge.speed_profile_to_rpm_bridge:main',
            'pure_pursuit = planning_control_bridge.pure_pursuit_controller:main',
        ],
    },
)
```

---

## 🚀 Launch Files

### Pipeline A Launch File (수정)
**위치**: `/home/user1/ROS2_Workspace/KAI_ws/src/Planning/gps_global_planner/launch/gps_global_planner_launch.py`

```python
# cone_roi_publisher 노드 제거 또는 주석 처리
# Node(
#     package='gps_global_planner',
#     executable='cone_roi_publisher.py',
#     name='cone_roi_publisher',
#     remappings=[],  # 제거
# ),
```

### Control Bridge Launch File (신규)
**위치**: `/home/user1/ROS2_Workspace/KAI_ws/src/Control/planning_control_bridge/launch/bridge_launch.py`

```python
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='planning_control_bridge',
            executable='speed_profile_to_rpm',
            name='speed_profile_to_rpm_bridge',
            parameters=[{
                'wheel_radius': 0.235,
                'gear_ratio': 4.60,
                'look_ahead_distance': 2.0,
            }]
        ),
        Node(
            package='planning_control_bridge',
            executable='pure_pursuit',
            name='pure_pursuit_controller',
            parameters=[{
                'wheelbase': 2.8,
                'look_ahead_base': 2.0,
                'look_ahead_gain': 0.1,
                'max_steering_angle': 30.0,
            }]
        ),
    ])
```

---

## ✅ Testing Checklist

### 1. Build & Source
```bash
cd ~/ROS2_Workspace/KAI_ws
colcon build --packages-select planning_control_bridge
source install/setup.bash
```

### 2. Pipeline A Test
```bash
# Terminal 1: GPS processing (without cone_roi_publisher)
ros2 launch gps_global_planner gps_global_planner_launch.py

# Terminal 2: Cone classification with new topics
ros2 launch reference_path_classifier classify_cones_by_side.launch.py

# Terminal 3: Path planning
ros2 run cones_no_color reference_path_planning.py

# Terminal 4: Control bridge
ros2 launch planning_control_bridge bridge_launch.py
```

### 3. Pipeline B Test
```bash
# Single launch with topic remapping
ros2 launch cone_labeling_yb cone_labeling.launch.py \
  --ros-args -r /sorted_cones_time_ukf:=/cone/lidar/ukf \
             -r /fused_sorted_cones:=/cone/fused
```

### 4. Pipeline C Test
```bash
# Run with remapped topics
ros2 run cone_labeling_k potential_field.py \
  --ros-args -r /fused_sorted_cones:=/cone/fused
```

### 5. Topic Verification
```bash
# Check connections
ros2 topic info /cone/lidar
ros2 topic info /cone/fused
ros2 topic info /target_rpm_auto
ros2 topic info /steering_command

# Monitor data flow
ros2 topic hz /local_planned_path
ros2 topic hz /desired_speed_profile
ros2 topic hz /target_rpm_auto
```

---

## 📋 Summary

### 완료된 작업
1. ✅ 모든 Pipeline의 토픽명을 Perception 표준에 맞춤
2. ✅ ModifiedFloat32MultiArray → TrackedConeArray 메시지 타입 통일
3. ✅ Control 인터페이스 브릿지 노드 구현
4. ✅ Odometry 활용을 위한 코드 수정

### 주의사항
1. ⚠️ TrackedCone의 color 필드 enum 값 확인 필요 (red=1?)
2. ⚠️ cone_roi_publisher는 실행하지 않음
3. ⚠️ global_yaw_estimator는 deprecated (odometry 사용 권장)
4. ⚠️ Control 브릿지는 별도 패키지로 구현

### 다음 단계
1. 필드 테스트를 통한 각 Pipeline 검증
2. Control 파라미터 튜닝 (look-ahead, wheelbase 등)
3. 성능 모니터링 및 최적화

---

**작성일**: 2025-08-21
**작성자**: KAI Team / Claude Assistant