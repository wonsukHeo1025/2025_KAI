# 자율주행차 실시간 모니터링 대시보드 설계

## 개요
실제 자율주행차 운영 시 모든 토픽을 echo하거나 rviz로 시각화할 수 없는 환경에서, 터미널 기반 통합 모니터링 대시보드를 통해 시스템의 health status를 실시간으로 파악하는 방법론.

## 대시보드 구조

### 1. 시스템 전체 상태 (System Overview)
```
╔════════════════════════════════════════════════════════════════════╗
║  AUTONOMOUS VEHICLE HEALTH MONITOR - [TODO: FSM State]            ║
║  System Time: 14:32:15.243  |  Runtime: 00:05:23  |  Loop: 48Hz  ║
╚════════════════════════════════════════════════════════════════════╝
```

### 2. 핵심 모듈별 Health Status

## A. PERCEPTION MODULE

### Detection & Tracking
| Component | Topic | Check Criteria | Status |
|-----------|-------|---------------|--------|
| Camera 1 | `/usb_cam_1/image_raw` | Hz > 20 | GO [23.1Hz] |
| Camera 2 | `/usb_cam_2/image_raw` | Hz > 20 | NO-GO [0Hz] |
| LiDAR | `/ouster/points` | Hz > 10, points > 1000 | GO [10.2Hz, 32768pts] |
| YOLO Cam1 | `/camera_1/detections` | Hz > 15 | GO [18.5Hz] |
| YOLO Cam2 | `/camera_2/detections` | Hz > 15 | NO-GO [0Hz] |
| Cone Fusion | `/cone/fused` | Hz > 10, cones > 4 | GO [12.3Hz, 8 cones] |
| Cone Tracking | `/cone/fused/ukf` | Hz > 10 | GO [11.8Hz] |

**모니터링 로직:**
```python
# Detection Health Check
camera1_health = check_topic_hz("/usb_cam_1/image_raw", min_hz=20)
camera2_health = check_topic_hz("/usb_cam_2/image_raw", min_hz=20)

lidar_health = check_topic_hz("/ouster/points", min_hz=10) and \
               check_min_points("/ouster/points", min_points=1000)

yolo1_health = check_topic_hz("/camera_1/detections", min_hz=15)
yolo2_health = check_topic_hz("/camera_2/detections", min_hz=15)

cone_health = check_topic_hz("/cone/fused", min_hz=10) and \
              check_min_count("/cone/fused", min_cones=4)

tracking_health = check_topic_hz("/cone/fused/ukf", min_hz=10)
```

### Localization
| Component | Topic | Check Criteria | Status |
|-----------|-------|---------------|--------|
| IMU | `/imu/data` | Hz = 100±5 | GO [99.8Hz] |
| GPS | `/ublox_gps_node/fix` | Fix type, cov < 0.0002 | GO [RTK Fix, cov:0.00015] |
| Odometry | `/odometry/filtered` | Hz > 30 | GO [35.2Hz] |
| SLAM | TODO | TODO | TODO |

**모니터링 로직:**
```python
# GPS Quality Check
gps_health = msg.status.status >= 2 and \  # RTK Fix
             msg.position_covariance[0] < 0.0002 and \
             satellites_used > 8

# IMU Drift Check
imu_drift = calculate_gyro_bias(imu_buffer, window=1.0)  # 1초 윈도우
imu_health = abs(imu_drift) < 0.1  # deg/s

# Odometry Fusion Quality
odom_health = check_ekf_innovation(odom_msg) < threshold and \
              check_mahalanobis_distance(odom_msg) < 5.0
```

## B. PLANNING MODULE

### Path Planning
| Component | Topic | Check Criteria | Status |
|-----------|-------|---------------|--------|
| Global Path | `/resampled_path` | Waypoints > 100 | GO [523 pts] |
| Global Marker | `/global_path_marker` | Valid LINE_STRIP | GO |
| Cone Classification | `/left_cone_marker`, `/right_cone_marker` | Hz > 10 | GO [L:12Hz, R:12Hz] |
| Local Path | `/local_planned_path` | Hz > 20, length > 5m | GO [22.5Hz, 15m] |
| Speed Profile | `/desired_speed_profile` | Array size > 0 | GO [30 values, max:5.8m/s] |
| Corridor | `/drivable_corridor` | Valid triangles | GO [width:4.2m] |

**모니터링 로직:**
```python
# Path Validity Check
path_health = len(path.poses) > 10 and \
              check_path_continuity(path, max_gap=0.5) and \
              check_path_curvature(path, max_curvature=0.5)

# Speed Profile Safety
speed_health = max(speeds) < speed_limit and \
               check_acceleration(speeds, max_acc=3.0) and \
               check_jerk(speeds, max_jerk=5.0)

# Corridor Safety
corridor_health = min_width > 2.5 and max_width < 7.0 and \
                  check_cone_clearance(corridor, min_clearance=0.5)
```

### Behavior Planning (TODO: FSM Implementation)
| State | Condition Check | Status |
|-------|----------------|--------|
| MAPPING | TODO | TODO |
| ATTACK | TODO | TODO |
| STOPPING | TODO | TODO |
| E-STOP | `/estop` from cone_labeling_k | TODO |

## C. CONTROL MODULE

### Actuator Control
| Component | Topic | Check Criteria | Status |
|-----------|-------|---------------|--------|
| Steering Cmd | `/steering_command` | Hz > 50, |angle| < 30° | GO [52Hz, 12.5°] |
| Steering Feedback | `/encoder_angle` | Hz > 10, error < 2° | GO [10Hz, err:0.8°] |
| Speed Publisher | `/target_rpm_auto` | Hz = 100 | GO [100Hz] |
| RPM Mux | `/target_rpm` | Hz = 100, RPM ≤ 2000 | GO [100Hz, 850rpm] |
| Arduino Serial | `/throttle_data` | Hz = 100 | GO [99.8Hz] |
| CAN Speed TX | CAN 0x0C01EFD0 | 50ms period | GO [20Hz] |
| CAN Speed RX | `/current_speed` | MCU feedback | GO [856rpm] |

**모니터링 로직:**
```python
# Control Loop Health
steering_health = check_topic_hz("/steering_command", min_hz=50) and \
                  check_topic_hz("/encoder_angle", min_hz=10) and \
                  abs(cmd_angle - feedback_angle) < 2.0

throttle_health = check_topic_hz("/target_rpm", expected_hz=100, tolerance=5) and \
                  check_topic_hz("/throttle_data", expected_hz=100, tolerance=5) and \
                  abs(target_rpm - current_rpm) < 50  # RPM tracking error

# CAN Communication Health
can_motor_health = check_can_handshake() and \
                   check_can_life_counter() and \
                   can_error_count < 10  # per second

can_steering_health = check_can_heartbeat(0x07000001) and \
                      check_can_enable_ack()
```

## D. SAFETY SYSTEMS

### Critical Safety Checks
| Component | Signal/Topic | Check Criteria | Status |
|-----------|-------------|---------------|--------|
| E-STOP Hardware | `/throttle_data.estop` | Not pressed (False) | GO [OFF] |
| ASMS Mode | `/throttle_data.asms` | False=AUTO, True=MANUAL | AUTO [False] |
| Arduino VCU | Serial /dev/ttyACM1 | Connected, Hz=100 | GO [99.8Hz] |
| CAN Motor | 0x1801D0EF handshake | 0x55 → 0xAA response | GO [Connected] |
| CAN Steering | 0x07000001 heartbeat | Periodic messages | GO [Active] |
| AEB System | `/estop` from cone_labeling_k | Red cones < 7 | GO [2 red cones] |
| RPM Override | rpm_mux logic | ESTOP → 0 RPM | READY |

**모니터링 로직:**
```python
# Emergency System Check
safety_health = not estop_pressed and \
                asms_mode == "AUTO" and \
                can_heartbeat_alive and \
                arduino_connected

# Communication Health
comm_health = check_can_errors() < 10 and \  # errors per second
              check_serial_crc_errors() < 1 and \
              check_topic_timeouts(critical_topics) == 0
```

## 3. 통합 대시보드 디스플레이

### Terminal UI Layout
```
╔════════════════════════════════════════════════════════════════════╗
║                    AUTONOMOUS VEHICLE MONITOR                      ║
╠═══════════════════════╦════════════════════╦══════════════════════╣
║ PERCEPTION      [GO]  ║ PLANNING     [GO]  ║ CONTROL      [GO]   ║
║ ▪ Cam1     ✓ 23.1Hz  ║ ▪ Global   ✓ 523pts║ ▪ Steer    ✓ 52Hz  ║
║ ▪ Cam2     ✗ 0Hz     ║ ▪ Local    ✓ 22Hz  ║ ▪ RPM      ✓ 850    ║
║ ▪ LiDAR    ✓ 10.2Hz  ║ ▪ Speed    ✓ 5.8m/s║ ▪ CAN TX   ✓ 20Hz   ║
║ ▪ Fusion   ✓ 8 cones ║ ▪ Corridor ✓ 4.2m  ║ ▪ CAN RX   ✓ 856rpm ║
║ ▪ GPS      ✓ RTK Fix ║ ▪ Cones L:6 R:5    ║ ▪ Error    ✓ 0.8°   ║
║ ▪ IMU      ✓ 99.8Hz  ║ [TODO: FSM State]  ║ ▪ Arduino  ✓ 99.8Hz ║
╠═══════════════════════╩════════════════════╩══════════════════════╣
║ SAFETY SYSTEMS                                          [ALL CLEAR]║
║ ▪ E-STOP: ■OFF  ▪ MODE: ■AUTO □MANUAL  ▪ CAN: OK  ▪ AEB: 2 red  ║
╠════════════════════════════════════════════════════════════════════╣
║ CRITICAL ALERTS:                                                   ║
║ ⚠ GPS covariance increasing (0.00018 → 0.00025)                  ║
║ ⚠ Left cone detection sparse (only 3 cones in view)              ║
╠════════════════════════════════════════════════════════════════════╣
║ PERFORMANCE METRICS:                                               ║
║ CPU: 67% | RAM: 4.2GB/8GB | Latency: 42ms | FPS: 48.2           ║
╚════════════════════════════════════════════════════════════════════╝
```

## 4. 실시간 모니터링 구현

### ROS2 Monitor Node Structure
```python
class VehicleHealthMonitor:
    def __init__(self):
        # 토픽 구독자 초기화
        self.subscribers = {
            'camera1': self.create_subscription('/usb_cam_1/image_raw', ...),
            'camera2': self.create_subscription('/usb_cam_2/image_raw', ...),
            'lidar': self.create_subscription('/ouster/points', ...),
            'yolo1': self.create_subscription('/camera_1/detections', ...),
            'yolo2': self.create_subscription('/camera_2/detections', ...),
            'cone_fused': self.create_subscription('/cone/fused', ...),
            'cone_ukf': self.create_subscription('/cone/fused/ukf', ...),
            'gps': self.create_subscription('/ublox_gps_node/fix', ...),
            'imu': self.create_subscription('/imu/data', ...),
            'global_path': self.create_subscription('/resampled_path', ...),
            'local_path': self.create_subscription('/local_planned_path', ...),
            'speed_profile': self.create_subscription('/desired_speed_profile', ...),
            'steering_cmd': self.create_subscription('/steering_command', ...),
            'encoder_angle': self.create_subscription('/encoder_angle', ...),
            'target_rpm': self.create_subscription('/target_rpm', ...),
            'throttle_data': self.create_subscription('/throttle_data', ...),
            'current_speed': self.create_subscription('/current_speed', ...),
            # ... 추가 토픽들
        }
        
        # Health status 딕셔너리
        self.health_status = {
            'perception': {'camera': 'NO-GO', 'lidar': 'NO-GO', ...},
            'planning': {'global': 'NO-GO', 'local': 'NO-GO', ...},
            'control': {'steering': 'NO-GO', 'throttle': 'NO-GO', ...},
            'safety': {'estop': 'GO', 'mode': 'NO-GO', ...}
        }
        
        # 타이머 설정 (10Hz 업데이트)
        self.display_timer = self.create_timer(0.1, self.update_display)
        self.health_check_timer = self.create_timer(0.5, self.check_health)
    
    def check_topic_health(self, topic_name, min_hz, max_latency):
        """토픽 health check 로직"""
        current_time = self.get_clock().now()
        last_msg_time = self.last_msg_times.get(topic_name)
        
        if last_msg_time:
            dt = (current_time - last_msg_time).nanoseconds / 1e9
            hz = 1.0 / dt if dt > 0 else 0
            
            if hz >= min_hz and dt < max_latency:
                return 'GO'
        return 'NO-GO'
    
    def update_display(self):
        """터미널 UI 업데이트"""
        os.system('clear')  # Linux/Mac
        print(self.generate_dashboard())
```

## 5. 알람 및 로깅 시스템

### Priority Levels
1. **CRITICAL** (즉시 정지 필요)
   - E-STOP 활성화
   - CAN 통신 두절
   - 모든 센서 실패
   
2. **WARNING** (성능 저하)
   - GPS 정확도 감소
   - 콘 감지 부족 (<4개)
   - 제어 추종 오차 증가
   
3. **INFO** (모니터링)
   - State 변경
   - Lap 완료
   - 속도 프로파일 변경

### Data Logging
```python
# 블랙박스 형태의 순환 버퍼 로깅
class BlackBoxLogger:
    def __init__(self, buffer_size=10000):
        self.buffer = deque(maxlen=buffer_size)
        
    def log_health_snapshot(self):
        snapshot = {
            'timestamp': time.time(),
            'health_status': self.health_status.copy(),
            'critical_values': {
                'speed': self.current_speed,
                'steering': self.current_steering,
                'gps_cov': self.gps_covariance,
                'cone_count': self.visible_cones
            }
        }
        self.buffer.append(snapshot)
```

## 6. 원격 모니터링 지원

### WebSocket 구현 아키텍처

#### 1. ROS2 → WebSocket Bridge Node
```python
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import asyncio
import websockets
import json
import threading
from datetime import datetime

class MonitorWebSocketBridge(Node):
    def __init__(self):
        super().__init__('monitor_websocket_bridge')
        
        # WebSocket 서버 설정
        self.ws_port = 8765
        self.ws_host = '0.0.0.0'  # 모든 인터페이스에서 접속 허용
        self.connected_clients = set()
        
        # 상태 데이터
        self.system_state = {
            'perception': {},
            'planning': {},
            'control': {},
            'safety': {}
        }
        
        # ROS2 토픽 구독 (실제 토픽들)
        self.setup_subscribers()
        
        # WebSocket 서버 시작
        self.ws_thread = threading.Thread(target=self.run_websocket_server)
        self.ws_thread.daemon = True
        self.ws_thread.start()
        
        # 주기적 브로드캐스트 (10Hz)
        self.create_timer(0.1, self.broadcast_status)
    
    def setup_subscribers(self):
        """모든 모니터링 토픽 구독"""
        # Perception
        self.create_subscription(Image, '/usb_cam_1/image_raw', 
            lambda msg: self.update_hz('cam1', msg.header.stamp), 10)
        self.create_subscription(Image, '/usb_cam_2/image_raw',
            lambda msg: self.update_hz('cam2', msg.header.stamp), 10)
        self.create_subscription(PointCloud2, '/ouster/points',
            lambda msg: self.update_lidar(msg), 10)
        
        # Control
        self.create_subscription(Float32, '/steering_command',
            lambda msg: self.update_steering_cmd(msg), 10)
        self.create_subscription(Int32, '/target_rpm',
            lambda msg: self.update_rpm(msg), 10)
        self.create_subscription(ThrottleData, '/throttle_data',
            lambda msg: self.update_throttle(msg), 10)
    
    async def websocket_handler(self, websocket, path):
        """새 클라이언트 연결 처리"""
        self.connected_clients.add(websocket)
        try:
            # 초기 상태 전송
            await websocket.send(json.dumps({
                'type': 'initial',
                'data': self.system_state
            }))
            
            # 클라이언트 메시지 처리
            async for message in websocket:
                data = json.loads(message)
                if data.get('type') == 'command':
                    await self.handle_command(data['command'])
                    
        except websockets.exceptions.ConnectionClosed:
            pass
        finally:
            self.connected_clients.remove(websocket)
    
    def run_websocket_server(self):
        """WebSocket 서버 실행"""
        asyncio.new_event_loop().run_until_complete(
            websockets.serve(self.websocket_handler, self.ws_host, self.ws_port)
        )
        asyncio.get_event_loop().run_forever()
    
    async def broadcast_to_all(self, data):
        """모든 연결된 클라이언트에 데이터 전송"""
        if self.connected_clients:
            message = json.dumps(data)
            await asyncio.gather(
                *[client.send(message) for client in self.connected_clients]
            )
```

#### 2. 웹 기반 모니터링 대시보드 (HTML/JS)
```html
<!DOCTYPE html>
<html>
<head>
    <title>AV Health Monitor</title>
    <style>
        .status-box { 
            padding: 10px; 
            margin: 5px; 
            border-radius: 5px; 
        }
        .status-go { background: #4CAF50; color: white; }
        .status-nogo { background: #f44336; color: white; }
        .hz-display { font-family: monospace; font-size: 14px; }
        .mode-inactive { color: #888; }
        .mode-active { color: #4CAF50; font-weight: bold; }
    </style>
</head>
<body>
    <h1>Autonomous Vehicle Health Monitor</h1>
    
    <div id="connection-status">Disconnected</div>
    
    <div class="dashboard">
        <!-- Perception Status -->
        <div class="module">
            <h2>PERCEPTION</h2>
            <div id="cam1-status" class="status-box">
                Camera 1: <span class="hz-display">--Hz</span>
            </div>
            <div id="cam2-status" class="status-box">
                Camera 2: <span class="hz-display">--Hz</span>
            </div>
            <div id="lidar-status" class="status-box">
                LiDAR: <span class="hz-display">--Hz, -- pts</span>
            </div>
        </div>
        
        <!-- Control Status -->
        <div class="module">
            <h2>CONTROL</h2>
            <div id="steering-status" class="status-box">
                Steering: <span class="hz-display">--Hz, --°</span>
            </div>
            <div id="rpm-status" class="status-box">
                RPM: <span class="hz-display">-- rpm</span>
            </div>
        </div>
        
        <!-- Safety Status -->
        <div class="module">
            <h2>SAFETY</h2>
            <div id="estop-status" class="status-box">
                E-STOP: <span>--</span>
            </div>
            <div id="mode-status">
                <span id="mode-auto" class="mode-inactive">AUTO</span> | 
                <span id="mode-manual" class="mode-inactive">MANUAL</span>
            </div>
        </div>
    </div>
    
    <script>
        const ws = new WebSocket('ws://localhost:8765');
        
        ws.onopen = () => {
            document.getElementById('connection-status').textContent = 'Connected';
            document.getElementById('connection-status').style.color = 'green';
        };
        
        ws.onmessage = (event) => {
            const data = JSON.parse(event.data);
            updateDashboard(data);
        };
        
        ws.onclose = () => {
            document.getElementById('connection-status').textContent = 'Disconnected';
            document.getElementById('connection-status').style.color = 'red';
        };
        
        function updateDashboard(data) {
            // Update Hz displays
            if (data.perception) {
                updateHzDisplay('cam1-status', data.perception.cam1_hz);
                updateHzDisplay('cam2-status', data.perception.cam2_hz);
                updateLidarDisplay(data.perception.lidar);
            }
            
            if (data.control) {
                updateSteeringDisplay(data.control.steering);
                updateRpmDisplay(data.control.rpm);
            }
            
            if (data.safety) {
                updateSafetyDisplay(data.safety);
            }
        }
        
        function updateHzDisplay(elementId, hz) {
            const element = document.getElementById(elementId);
            const hzSpan = element.querySelector('.hz-display');
            hzSpan.textContent = `${hz.toFixed(1)}Hz`;
            
            // Color coding
            element.className = hz > 0 ? 'status-box status-go' : 'status-box status-nogo';
        }
    </script>
</body>
</html>
```

#### 3. 실행 방법
```bash
# 1. WebSocket 브릿지 노드 실행
ros2 run monitoring monitor_websocket_bridge

# 2. 웹 브라우저에서 대시보드 열기
# http://[차량IP]:8080/dashboard.html

# 3. 또는 Python 클라이언트로 접속
python3 monitor_client.py --host [차량IP] --port 8765
```

#### 4. Python 모니터링 클라이언트
```python
#!/usr/bin/env python3
import asyncio
import websockets
import json
import argparse
from rich.console import Console
from rich.table import Table
from rich.live import Live

class RemoteMonitorClient:
    def __init__(self, host, port):
        self.uri = f"ws://{host}:{port}"
        self.console = Console()
        self.data = {}
    
    async def connect(self):
        async with websockets.connect(self.uri) as websocket:
            self.console.print(f"[green]Connected to {self.uri}[/green]")
            
            # 실시간 테이블 업데이트
            with Live(self.generate_table(), refresh_per_second=10) as live:
                async for message in websocket:
                    self.data = json.loads(message)
                    live.update(self.generate_table())
    
    def generate_table(self):
        """Rich 테이블 생성"""
        table = Table(title="Vehicle Health Monitor")
        
        table.add_column("Module", style="cyan")
        table.add_column("Component", style="magenta")
        table.add_column("Status", style="green")
        table.add_column("Value", style="yellow")
        
        # Perception
        if 'perception' in self.data:
            p = self.data['perception']
            table.add_row("PERCEPTION", "Camera 1", 
                self.get_status(p.get('cam1_hz', 0) > 20),
                f"{p.get('cam1_hz', 0):.1f} Hz")
            table.add_row("", "Camera 2",
                self.get_status(p.get('cam2_hz', 0) > 20),
                f"{p.get('cam2_hz', 0):.1f} Hz")
            table.add_row("", "LiDAR",
                self.get_status(p.get('lidar_hz', 0) > 10),
                f"{p.get('lidar_hz', 0):.1f} Hz, {p.get('lidar_points', 0)} pts")
        
        return table
    
    def get_status(self, condition):
        return "[green]GO[/green]" if condition else "[red]NO-GO[/red]"

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument('--host', default='localhost')
    parser.add_argument('--port', default=8765, type=int)
    args = parser.parse_args()
    
    client = RemoteMonitorClient(args.host, args.port)
    asyncio.run(client.connect())
```

#### 5. 보안 고려사항
```python
# SSL/TLS 지원 (production)
ssl_context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
ssl_context.load_cert_chain('cert.pem', 'key.pem')

await websockets.serve(
    websocket_handler,
    host, port,
    ssl=ssl_context
)

# 인증 추가
async def authenticate(websocket):
    auth_msg = await websocket.recv()
    auth_data = json.loads(auth_msg)
    
    if auth_data.get('token') != SECRET_TOKEN:
        await websocket.send(json.dumps({'error': 'Unauthorized'}))
        await websocket.close()
        return False
    return True
```

## 7. 자동 복구 시나리오

### Graceful Degradation
```python
def handle_sensor_failure(self, failed_sensor):
    if failed_sensor == 'gps':
        # GPS 실패 시 SLAM only 모드
        self.switch_to_slam_only_mode()
    elif failed_sensor == 'camera':
        # 카메라 실패 시 LiDAR only 모드
        self.switch_to_lidar_only_mode()
    elif failed_sensor == 'lidar':
        # LiDAR 실패 시 안전 정지
        self.initiate_safe_stop()
```

## 8. 필수 모니터링 체크리스트

### 출발 전 체크 (Pre-flight)
- [ ] 모든 센서 연결 확인
- [ ] CAN 통신 정상
- [ ] Arduino VCU 응답
- [ ] GPS RTK Fix 획득
- [ ] IMU 캘리브레이션 완료
- [ ] 충분한 콘 감지 (>6개)

### 주행 중 체크 (In-flight)
- [ ] 센서 Hz 유지
- [ ] 제어 추종 오차 < 임계값
- [ ] CPU/Memory 사용률 < 80%
- [ ] 통신 지연 < 100ms
- [ ] 경로 생성 연속성

### 비상 시나리오
- [ ] E-STOP 즉시 응답
- [ ] Manual Override 가능
- [ ] 데이터 로깅 정상
- [ ] 알람 시스템 작동

## 결론

이 모니터링 대시보드는 자율주행차의 모든 핵심 컴포넌트를 실시간으로 감시하며, GO/NO-GO 형태의 명확한 health status를 제공한다. 터미널 기반 UI로 리소스를 최소화하면서도 필수 정보를 한눈에 파악할 수 있으며, 문제 발생 시 즉각적인 알람과 자동 복구 시나리오를 통해 안전성을 보장한다.