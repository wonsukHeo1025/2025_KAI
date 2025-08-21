# Perception

## ⚠️ Migration in Progress
- **토픽 마이그레이션**: `/sorted_cones_time` → `/cone/` 체계로 변경 중
- **메시지 타입 통일**: ModifiedFloat32MultiArray → TrackedConeArray
- **Control 브리지**: 구현 가이드 제공 (TOPIC_MIGRATION_GUIDE.md)
- **상세 내용**: TOPIC_MIGRATION_GUIDE.md 참조

### 현재 Perception 토픽 체계
```
/cone/fused         [TrackedConeArray] - 융합된 콘 데이터
/cone/fused/ukf     [TrackedConeArray] - UKF 추적된 융합 콘
/cone/lidar         [TrackedConeArray] - LiDAR 콘 데이터  
/cone/lidar/ukf     [TrackedConeArray] - UKF 추적된 LiDAR 콘
/odometry/filtered  [Odometry]         - EKF 융합 오도메트리
```

## Detection

- 객체 인식
    - 카메라 → 이미지 토픽 → YOLO 바운딩박스
    - 라이다 → 포인트 클라우드 토픽 → 클러스터링 → 콘의 x, y, z 좌표 → 중심좌표에서 콘의 바운딩큐브 역산
    - 2D 사영, YOLO BB와 라이다 BB IoU 헝가리안 매칭 → 콘의 좌표와 색깔
    - **주의**: calico와 prism 패키지가 중복으로 sensor fusion 구현 중 (하나만 선택 권장)

## Tracking

- 객체 추적
    - 콘의 좌표와 색깔 → UKF → 트랙 id를 부여한 콘 인스턴스
    - 출력 데이터 강화: 최종 출력은 각 콘의 State와 공분산을 함께 포함. `[ID, x, y, z, vx, vy, vz, P]`와 같이 추정된 상대 속도와 불확실성(P)까지 포함하면, 후단 모듈의 예측 성능을 향상시킬 수 있음.
    - 동적 노이즈 제거: 추정된 상대 속도(vx, vy, vz)는 정적인 콘의 경우 0에 가깝게 수렴해야 함. 이를 통해 움직이는 노이즈(사람 등)와 정적인 콘을 구분하고, 맵핑 대상에서 제외하여 강건성을 높일 수 있음.

## Localization

- 실시간 위치 추정 (Odometry)
    - 차량의 2D 상태:
        $$x^r_k = \begin{bmatrix} x^r(k) & y^r(k) & \theta^r(k) \end{bmatrix}^T$$
    - 운동 모델:
        $$x^r_k = f(x^r_{k-1}, u_k, \epsilon_u)$$
    - 구현: 9축 IMU 토픽 + RTK-GPS 토픽 → EKF fusion → 느슨한 결합(Loosely-Coupled) 오도메트리 토픽 발행
        - `nav_msgs/msg/Odometry`
            
- 칼만 필터 파라미터 튜닝
    - 목표는 IMU의 부드러움과 절대 센서(GPS/LiDAR)의 정확성 사이에서 최적의 균형을 찾는 것.
    - 필터 성능은 Q(프로세스 노이즈)와 R(측정 노이즈) 값에 의해 결정됨.
        - P(상태의 불확실성): Q와 R값을 이용해 매 iteration마다 업데이트되는 현재 상태의 불확실성.
        - Q (추정 장비와 모델의 불확실성): 차량 정지 상태에서 IMU 자이로 데이터의 분산 및 바이어스을 측정하여 설정.
        - R (측정 장비와 모델의 불확실성): 등속 직선 주행 시 GPS 헤딩 데이터의 분산을 측정하여 설정.

### Simultaneous Localization and Mapping (SLAM) - (Not Implemented)

- 역할: 오도메트리, 라이다 관측치를 이용해 차량의 위치를 정밀 보정하고, 콘의 전역 지도를 생성하여 주행 성능 극대화.
- Lap 1: Mapping & Exploration
    1. `Localization`의 오도메트리 토픽을 초기 추정치로 사용.
    2. 인식된 콘(Landmark)과 오도메트리 정보를 Factor Graph에 누적하여 맵 빌드.
    3. 오탐지/노이즈 처리: 관측 지속성 기반 필터링 적용. 최소 N회 이상 동일 위치에서 관측된 콘만 유효한 랜드마크로 인정하여 맵에 추가.
- Lap 2: Localization & Attack
    1. 출발점 재인식 시 루프 클로저 발생 → 그래프 최적화 수행.
    2. 오차가 보정된 '정밀 글로벌 콘 맵' 최종 생성.
    3. SLAM을 'Localization-only' 모드로 전환. 생성된 맵과 실시간 콘을 매칭하여 GPS보다 정확하고 안정적인 Pose 추정.

---

# Planning

## 계층적 구조

- GPS에 의존하는 단순한 Follower 모듈과 GPS 끊김 시 활성화되는 Local planner의 이분법적 접근은 모드 전환 시 급격한 제어값 불연속과 발산 위험을 초래함.
- 따라서 다음과 같은 계층적 제어 구조가 필수적임: Global Planning → Behavior Planning → Local Planning → Trajectory Generation
    - **Global Planning**: GPS 좌표 기반으로 전체 주행 경로를 한 번 생성하여 Reference Line 제공
    - **Behavior Planning**: 현재 차량 상태와 Global Path를 비교하여 Local Goal을 동적으로 결정
    - **Local Planning**: 인지 정보를 기반으로 장애물 회피와 목표 추종을 동시에 달성하는 실시간 경로 생성
    - **Trajectory Generation**: 공간적 경로와 시간적 속도 프로파일을 통합한 최종 궤적 출력
- GPS 상태와 무관하게 차량의 직접 제어는 항상 Local Planner가 담당하며, GPS 신호 품질 저하 시 공분산 기반 가중치(`gps_health_weight`)를 0과 1 사이에서 부드럽게 변화시켜 자연스러운 모드 전환을 구현함.

## 제공 파이프라인 (3가지 선택)

- **Pipeline A**: GPS 기반 분류 + Python 경로 생성
    - `gps_global_planner` → `reference_path_classifier` → `cones_no_color`
    - 안정성 최우선, 30-40Hz 처리 속도
- **Pipeline B**: C++ 4-노드 체인 파이프라인  
    - `cone_labeling_yb` (4개 C++ 노드: classifier → connector → interpolator → speed_planning)
    - 40-50Hz 처리 속도, 메모리 효율적
- **Pipeline C**: Potential Field 기반
    - `cone_labeling_k` (실행 파일: `potential_field`)
    - 실험적 접근, 10Hz 처리 속도

## Global Path Planning

- **역할**: 출발지부터 목적지까지의 전체 Reference Line 생성 및 관리
- **구현 노드** (`gps_global_planner` 패키지):
    - `gps_to_local_cartesian`: GPS(NavSatFix) → 로컬 XY 좌표 변환, 구면 지구 근사 사용
    - `local_cartesian_path_publisher`: CSV 경로를 0.2m 간격으로 재샘플링 → `/resampled_path` 발행
    - `vehicle_tf_broadcaster`: reference → base_link → {gps_antenna, os_sensor} TF 트리 관리
    - `status_colored_path_publisher`: GPS 정확도 기반 경로 시각화 (cov_threshold=0.0002)
    - `global_yaw_estimator_node`: 궤적 기반 방향 추정, EMA 필터(α=0.2) 적용
- **데이터 흐름**:
    - 트랙 수동 주행 → RTK-GPS 경로 저장 → CSV 파일로 보관
    - 저장된 경로를 Frenet Frame의 기준선으로 활용
    - `/global_path_marker` 토픽으로 전체 경로 시각화 (LINE_STRIP 마커)
- **사전 정보 활용**: 
    - "차선 폭 5m, 좌/우 색상 고정" 등의 트랙 제약조건을 Factor로 활용
    - 한쪽 콘이 보이지 않을 때 반대쪽 콘과 기준 경로를 이용해 가상 콘 생성
    - Global Path를 SLAM의 Initial Guess로 제공하여 수렴 속도 향상

## Behavior Planning - (Partially Implemented)

- **역할**: 현재 상황을 기반으로 차량의 미션 수행 전략과 행동 모드를 결정하는 최상위 의사결정 모듈
- **FSM (Finite State Machine) 구현**:
    - **States 정의**:
        - `MAPPING`: 첫 번째 랩에서 트랙 학습 및 맵 구축
        - `ATTACK`: 두 번째 랩에서 최적 성능 주행
        - `STOPPING`: 정지 구간 진입 시 감속 및 정지
        - `MISSION_COMPLETE`: 미션 완료 후 대기
    - **Transition Rules**:
        - `MAPPING` → `ATTACK`: 루프 클로저 감지 또는 1랩 거리 달성 시
        - `MAPPING`/`ATTACK` → `STOPPING`: 적색 콘 연속 감지 시
        - `ATTACK` → `MISSION_COMPLETE`: 2랩 주행 완료 시
        - Fallback 로직: 센서 실패 시 안전 모드로 자동 전환

## Local Path Planning

- **역할**: 실시간 콘 정보를 기반으로 주행 가능한 경로 생성
- **콘 분류** (`reference_path_classifier`):
    - KD-Tree(nanoflann) + OpenMP 병렬화로 O(log N) 최근접점 검색
    - Frenet 좌표 변환으로 좌/우 판별, N_MAX=4.0m 이내 콘만 유효
    - 입력: `/cone/lidar` (마이그레이션 중, 기존: `/sorted_cones_time`) → 출력: `/left_cone_marker`, `/right_cone_marker`
- **구현 방식**:
    
    ### 1. Delaunay 기반 경로 생성 (Primary - `cones_no_color`)
    - **처리 노드**:
        - `cone_safe_zone`: 콘 안전 반경 생성 → `/drivable_corridor` (TRIANGLE_LIST)
        - `reference_path_planning`: Delaunay + B-Spline → `/local_planned_path` (Path)
    - **데이터 흐름**:
        ```
        좌/우 분류된 콘 → scipy.spatial.Delaunay 삼각화 → 좌-우 연결 엣지 필터링(≤6m)
        → 중점 추출 → 최근접 이웃으로 정렬 → B-Spline(k=3) 보간 
        → arc_step=0.5m 재샘플링 → base_link 프레임 변환 → Local Path
        ```
    - **주요 파라미터**:
        - `max_lane_width`: 6.0m (좌우 콘 간 최대 허용 거리)
        - `arc_step`: 0.5m (경로 샘플링 간격)
        - `default_radius`: 1.2m (콘 안전 반경)
    
    ### 2. C++ 통합 경로 생성 (`cone_labeling_yb`)
    - **처리 노드 체인**:
        - `cone_classifier`: BFS 클러스터링(eps=4m) → 좌/우 시드 기반 분류
        - `cone_delaunay_connector`: OpenCV Subdiv2D → 8m 이하 좌-우 엣지만 추출
        - `midpoint_bspline_interpolator`: de Boor 알고리즘으로 3차 B-spline 보간
    - **특징**: 전체 C++ 구현으로 40-50Hz 고속 처리
    
    ### 3. Potential Field 기반 경로 생성 (`cone_labeling_k`)
    - **그리드 생성**: X[-15,15], Y[-8,15], 해상도 0.1m
    - **필드 계산**: 각 콘에 가우시안 척력장(AMP=1.5, σ=0.9) 생성
    - **경로 추출**: 8방향 탐색으로 Trough(골) 검출 → B-Spline 보간
    - **AEB 시스템**: 전방 영역 빨간 콘 7개 초과 시 `/estop` 발행

    ### 4. 경로 최적화 (`line_optimizer`)
    - **QP (Quadratic Programming) 정식화**:
        $$\text{minimize} \quad \sum_{i=1}^{N-1} \|p_{i+1} - 2p_i + p_{i-1}\|^2 + 1000 \times (\text{cone penalty)}$$
        
        subject to:
        - $\alpha_{min}[i] \leq \alpha[i] \leq \alpha_{max}[i]$ (코리도어 경계)
        - path[i] = centerline[i] + α[i] × normal[i]
    - **구현**: cvxpy + OSQP 솔버, 단발성 실행(실시간 아님)

## Speed Planning

- **역할**: 생성된 경로의 기하학적 특성을 분석하여 안전한 속도 프로파일 생성
- **구현 노드** (`cone_labeling_yb/speed_planning`):
    - 입력: `/local_planned_path` (Path)
    - 출력: `/desired_speed_profile` (Float32MultiArray), `/speed_markers` (시각화)
- **속도 계획 알고리즘**:
    1. **곡률 계산**: 3점 외접원 방법으로 국소 곡률 추출
    2. **속도 제한**: $$v_{max} = \sqrt{\frac{a_{lateral,max}}{\kappa}}$$
        - $a_{lateral,max}$: 3.0 m/s² (최대 횡방향 가속도)
    3. **전진 패스**: $v[i+1] \leq \sqrt{v[i]^2 + 2 \cdot a_{long\_max} \cdot \Delta s}$
    4. **후진 패스**: $v[i] \leq \sqrt{v[i+1]^2 + 2 \cdot a_{brake\_max} \cdot \Delta s}$
    5. **스무딩**: 3점 가중 이동평균 [0.25, 0.5, 0.25]
- **제약 조건**:
    - 종방향 가속도: ±3.0 m/s² (a_long_max)
    - 제동 가속도: -3.5 m/s² (a_brake_max)
    - 변화 감지 임계값: diff_eps=0.05
- **상태별 속도 조정**:
    - `MAPPING`: 보수적 속도 (안전 마진 증가)
    - `ATTACK`: 공격적 속도 (한계 성능 추구)
    - `STOPPING`: 점진적 감속 프로파일

## Trajectory Generation

- **역할**: 공간적 경로(Path)와 시간적 속도 계획(Speed Profile)을 통합하여 시공간 궤적 생성
- **Multi-stage 접근**:
    1. **전역 제약 계산**: Global Path 기반 각 구간별 최대 허용 속도 사전 계산
    2. **지역 속도 최적화**: Local Path의 실시간 특성을 반영한 속도 프로파일 생성
    3. **시간 통합**: 각 웨이포인트에 시간 정보 할당 → `(x, y, θ, v, t)` 형태의 궤적
- **출력 형식**:
    - `/local_planned_path`: nav_msgs/Path (공간 경로)
    - `/desired_speed_profile`: Float32MultiArray (속도 배열)
    - `/final_waypoints`: MarkerArray (시각화용 웨이포인트)

## MPC 기반 통합 Motion Planning (Not Implemented)

- **목적**: 예측 제어를 통한 최적 경로 및 속도 동시 계획
- **비용 함수 설계**:
    $$J = \sum_{k=0}^{N-1} \left[ w_1 d_{lateral,k}^2 + w_2 d_{heading,k}^2 + w_3 \kappa_k^2 + w_4 (v_k - v_{ref,k})^2 + w_5 a_k^2 \right]$$
    - $d_{lateral}$: 경로 이탈 거리
    - $d_{heading}$: 방향 오차
    - $\kappa$: 경로 곡률
    - $v - v_{ref}$: 목표 속도 추종 오차
    - $a$: 가속도 (연료 효율성)
- **제약 조건**:
    - 차량 동역학 모델 (Bicycle/Kinematic)
    - 콘과의 최소 안전 거리
    - 액추에이터 한계 (최대 조향각, 최대 가감속)
- **실시간 처리**: 
    - 예측 구간: 2-3초 (20-30 steps)
    - 제어 주기: 50Hz
    - Warm-start 및 조기 종료 전략

---

# Control

## Vehicle Control Architecture

- 역할: Planning 단계에서 생성된 목표 궤적을 실제 차량이 추종하도록 하는 통합 제어 시스템.
- 구조: 계층적 제어 아키텍처 - High Level (경로 추종) → Mid Level (제어 명령 생성) → Low Level (액추에이터 구동)
- 안전 시스템: 하드웨어(Arduino VCU) + 소프트웨어(ROS2) 이중화 비상정지 시스템으로 안전성 확보.

## Lateral Control

- 역할: 생성된 궤적(또는 경로)을 추종하기 위한 조향 제어 명령 생성.
- 구현 옵션:
    1. Pure Pursuit: Local Path, Current Speed → Pure Pursuit 알고리즘 → 목표 조향각(Ackermann Steering Angle) 계산.
    2. MPC 기반 제어: 생성된 로컬 경로와 차량의 현재 위치를 차이로 하고 목표 조향각을 출력하는 MPC 적용 가능
        - Cost 1, Lateral Error: 차량의 예측 위치와 Local Path의 거리 차이
        - Cost 2, Heading Error: 차량의 예측 방향과 Local Path의 접선 방향의 차이
        - Cost 3, Steering rate: 스티어링이 너무 급격하지 않도록 제어
        - Local Path, 현재 차량 상태 → MPC 제어기 → 최적의 target steering angle

## Longitudinal Control

- 역할: 생성된 궤적상의 어느 점에 대한 목표 속력을 추종하기 위한 추진 제어 명령 생성.
- 구현 옵션:
    1. PID 제어: Trajectory generation 단계에서 생성된 속도 프로파일, 현재 target speed를 받아 PID 제어기를 통한 모터 스로틀 컨트롤
    2. MPC 기반 제어: 생성된 Trajectory의 target speed와 현재 속도의 차이를 입력으로 하고 목표 throttle 값을 출력으로 하는 MPC 적용 가능.
        - Cost 1, Speed Error: 차량의 예측 속도와 목표 속도의 차이
        - Cost 2, Accel, Jerk Control: 급가속, 급감속 제어
        - 타겟 속도 프로파일 → MPC 제어기 → 최적의 target throttle
        - Target speed - throttle - motor - vehicle - actual speed 까지 이어지는 systemic model을 잘 구해야 함. low level control과 겹침.

## 🔴 Planning-Control Interface Gap (구현 가이드 제공)

### ⚠️ 구현 상태
- **상세 구현 가이드**: TOPIC_MIGRATION_GUIDE.md 참조
- **브리지 노드 코드**: 완전한 구현 코드 제공됨
- **패키지 구조**: planning_control_bridge 패키지 템플릿 제공

### 현재 인터페이스 불일치 상황

| 기능 | Planning 출력 | Control 입력 | 갭 분석 |
|------|--------------|-------------|---------|
| **속도 제어** | `/desired_speed_profile`<br>(Float32MultiArray, m/s 배열) | `/target_rpm_auto`<br>(Int32, 단일 RPM) | ❌ 연결 안됨<br>배열→단일값 변환 필요<br>m/s→RPM 변환 필요 |
| **조향 제어** | `/local_planned_path`<br>(Path, 경로 좌표) | `/steering_command`<br>(Float32, degrees) | ❌ 연결 안됨<br>Pure Pursuit 필요 |
| **긴급정지** | `/estop`<br>(UInt8, 0/1) | Arduino ESTOP<br>(하드웨어) | ⚠️ 부분 연결<br>통합 로직 필요 |
| **속도 피드백** | m/s 기대 | `/current_speed`<br>(Int32, RPM) | ❌ 단위 불일치 |

### 필요한 브릿지 노드 명세

#### 1. speed_profile_to_rpm_bridge (구현 코드 제공됨 - TOPIC_MIGRATION_GUIDE.md)
```python
class SpeedProfileToRPMBridge:
    """속도 프로파일을 단일 RPM 명령으로 변환"""
    
    # 입력
    - /local_planned_path (Path) - 경로 좌표
    - /desired_speed_profile (Float32MultiArray) - 각 경로점 속도
    - /odometry/filtered (Odometry) - 현재 차량 위치 (Perception에서 제공)
    
    # 출력
    - /target_rpm_auto (Int32) - 목표 RPM
    
    # 변환 공식
    wheel_radius = 0.235  # m (타이어 반경)
    gear_ratio = 4.60     # 기어비
    rpm = (speed_mps * 60) / (2 * π * wheel_radius) * gear_ratio
    
    # 핵심 로직
    1. 현재 차량 위치에서 가장 가까운 경로점 찾기
    2. Look-ahead 거리만큼 앞선 점의 속도 선택
    3. m/s → RPM 변환
    4. 제한: 0 ≤ RPM ≤ 2000
```

#### 2. pure_pursuit_controller (구현 코드 제공됨 - TOPIC_MIGRATION_GUIDE.md)
```python
class PurePursuitController:
    """경로를 조향 명령으로 변환"""
    
    # 입력
    - /local_planned_path (Path) - 목표 경로
    - /odometry/filtered (Odometry) - 현재 위치와 속도
    - /current_speed (Int32) - 현재 속도 (RPM, 옵션)
    
    # 출력
    - /steering_command (Float32) - 목표 조향각 (degrees)
    
    # 파라미터
    - look_ahead_base: 2.0  # 기본 전방주시 거리 (m)
    - look_ahead_gain: 0.1  # 속도 비례 계수
    - wheelbase: 2.8  # 축거 (m)
    
    # 핵심 알고리즘
    1. Look-ahead 거리 계산: L = look_ahead_base + look_ahead_gain * v
    2. 목표점 선택: 경로상 L 거리의 점
    3. 조향각 계산: δ = atan2(2 * wheelbase * sin(α), L)
       where α = 목표점까지의 상대 각도
```

#### 3. estop_integrator (구현 필요)
```python
class EstopIntegrator:
    """Planning과 Control의 ESTOP 통합"""
    
    # 입력
    - /estop (UInt8) - Planning에서 (cone_labeling_k)
    - /throttle_data (ThrottleData) - Arduino에서
    
    # 출력
    - /integrated_estop (Bool) - 통합 긴급정지 신호
    - /target_rpm_override (Int32) - 강제 0 RPM
    
    # 로직
    if software_estop or hardware_estop:
        publish_rpm_override(0)
        publish_integrated_estop(True)
```

### 임시 해결책 (내일 구현 전까지)

#### 방법 1: 수동 RPM 설정
```bash
# 고정 RPM으로 테스트
ros2 run motor_control_cpp speed_publisher --ros-args -p rpm:=500
```

#### 방법 2: 간단한 원라이너 브릿지
```bash
# 첫번째 속도값만 사용하는 임시 브릿지
ros2 topic pub /target_rpm_auto std_msgs/Int32 \
  "data: 500" --rate 10
```

#### 방법 3: 최소 구현 스크립트
```python
#!/usr/bin/env python3
# minimal_bridge.py
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, Int32

class MinimalBridge(Node):
    def __init__(self):
        super().__init__('minimal_bridge')
        self.create_subscription(Float32MultiArray, 
            '/desired_speed_profile', self.callback, 10)
        self.pub = self.create_publisher(Int32, '/target_rpm_auto', 10)
        
    def callback(self, msg):
        if msg.data:
            # 첫 속도값 사용, 간단 변환 (실제: wheel_r=0.235, gear=4.6)
            rpm = int(msg.data[0] * 200)  # 임시 계수
            rpm = max(0, min(2000, rpm))
            self.pub.publish(Int32(data=rpm))

def main():
    rclpy.init()
    rclpy.spin(MinimalBridge())

if __name__ == '__main__':
    main()
```

### 구현 우선순위 및 체크리스트

#### Phase 1: 최소 동작 (1일차 - 내일)
- [ ] **speed_profile_to_rpm_bridge 구현**
  - 위치: Control 패키지 내 새 노드
  - 우선 첫 번째 속도값만 사용하는 단순 버전
  - 차량 파라미터: wheel_radius=0.235m, gear_ratio=4.60
  - 테스트: `/desired_speed_profile` → `/target_rpm_auto` 변환 확인

- [ ] **수동 조향 유지**
  - `/steering_command`에 0.0 발행
  - 또는 수동 조향 모드 사용

#### Phase 2: 조향 제어 (2-3일차)
- [ ] **pure_pursuit_controller 구현**
  - 위치: Control 패키지 내 새 노드
  - Look-ahead 거리 동적 조정
  - 차량 파라미터: wheelbase=2.8m
  - 테스트: 시뮬레이션 또는 저속 실차

- [ ] **속도 프로파일 개선**
  - 현재 위치 기반 속도 선택
  - Look-ahead 포인트 고려

#### Phase 3: 통합 테스트 (4-5일차)
- [ ] **ESTOP 통합**
- [ ] **전체 파이프라인 테스트**
- [ ] **파라미터 튜닝**

### 사용 가능한 Localization 토픽
- `/odometry/filtered` (Odometry) - EKF 융합된 위치+속도 정보 (Perception 제공)
- TF: `map` → `base_link` 변환

### 실제 구현 템플릿

#### speed_profile_to_rpm_bridge.py (전체 코드 - TOPIC_MIGRATION_GUIDE.md에 제공됨)
```python
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, Int32
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
import math

class SpeedProfileToRPMBridge(Node):
    def __init__(self):
        super().__init__('speed_profile_to_rpm_bridge')
        
        # 차량 파라미터
        self.declare_parameter('wheel_radius', 0.235)  # m
        self.declare_parameter('gear_ratio', 4.60)
        self.declare_parameter('look_ahead_distance', 2.0)  # m
        
        self.wheel_radius = self.get_parameter('wheel_radius').value
        self.gear_ratio = self.get_parameter('gear_ratio').value
        self.look_ahead = self.get_parameter('look_ahead_distance').value
        
        # 데이터 저장
        self.path = None
        self.speed_profile = None
        self.current_pose = None
        
        # 구독자
        self.create_subscription(Path, '/local_planned_path', 
                                self.path_callback, 10)
        self.create_subscription(Float32MultiArray, '/desired_speed_profile', 
                                self.speed_callback, 10)
        self.create_subscription(Odometry, '/odometry/filtered', 
                                self.odometry_callback, 10)
        
        # 발행자
        self.rpm_pub = self.create_publisher(Int32, '/target_rpm_auto', 10)
        
        # 타이머 (20Hz)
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
        """현재 위치에서 가장 가까운 경로점 인덱스 찾기"""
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
        """Look-ahead 거리에 해당하는 점 찾기"""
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
        """m/s to RPM 변환"""
        if speed_mps <= 0:
            return 0
        
        # 바퀴 회전 속도 (rev/s)
        wheel_rps = speed_mps / (2 * math.pi * self.wheel_radius)
        # 모터 RPM
        rpm = wheel_rps * 60 * self.gear_ratio
        
        return int(min(2000, max(0, rpm)))
    
    def timer_callback(self):
        """주기적 RPM 계산 및 발행"""
        # 데이터 확인
        if not self.path or not self.speed_profile:
            return
        
        # 기본값: 첫 속도 사용 (current_pose 없을 때)
        target_speed = self.speed_profile[0] if self.speed_profile else 0.0
        
        # current_pose 있으면 look-ahead 사용
        if self.current_pose:
            closest_idx = self.find_closest_point()
            if closest_idx >= 0:
                lookahead_idx = self.find_lookahead_point(closest_idx)
                
                # 속도 프로파일 범위 확인
                if lookahead_idx < len(self.speed_profile):
                    target_speed = self.speed_profile[lookahead_idx]
        
        # RPM 변환 및 발행
        target_rpm = self.speed_to_rpm(target_speed)
        
        msg = Int32()
        msg.data = target_rpm
        self.rpm_pub.publish(msg)
        
        # 디버그 로그 (1초마다)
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

#### 빌드 및 실행 방법
```bash
# 1. Control 패키지에 파일 추가
cd ~/ROS2_Workspace/KAI_ws/src/Control
mkdir -p planning_control_bridge/scripts
cp speed_profile_to_rpm_bridge.py planning_control_bridge/scripts/

# 2. 실행 권한 부여
chmod +x planning_control_bridge/scripts/speed_profile_to_rpm_bridge.py

# 3. package.xml 생성 (최소)
echo '<?xml version="1.0"?>
<package format="3">
  <name>planning_control_bridge</name>
  <version>0.0.1</version>
  <description>Planning-Control interface bridge</description>
  <maintainer email="you@example.com">Your Name</maintainer>
  <license>Apache-2.0</license>
  <exec_depend>rclpy</exec_depend>
  <export><build_type>ament_python</build_type></export>
</package>' > planning_control_bridge/package.xml

# 4. 빌드
cd ~/ROS2_Workspace/KAI_ws
colcon build --packages-select planning_control_bridge
source install/setup.bash

# 5. 실행
ros2 run planning_control_bridge speed_profile_to_rpm_bridge.py
```

## Low Level Control

- **역할**: 상위 제어기의 목표 조향각/속도 명령을 실제 액추에이터 구동 신호로 변환
- **시스템 구성**:
    
    ### 1. Arduino VCU (Vehicle Control Unit)
    - **위치**: `firmware/ArduinoMEGA/ArduinoMEGA.ino`
    - **포트**: `/dev/ttyACM1` (115200 bps)
    - **시리얼 패킷**: `[0xAA] [RPM_HIGH] [RPM_LOW] [FLAGS]`
        - RPM: 0-2000 범위, Big-endian
        - FLAGS: bit2=Reverse, bit1=E-STOP, bit0=Manual
    - **센서 처리**: 
        - 스로틀 페달(0-5V), Hall 센서 속도 측정
        - ESTOP, ASMS(Auto/Manual) 스위치 모니터링
        - 100Hz 주기 데이터 전송
    
    ### 2. ROS2 Motor Control (`motor_control_cpp`, `throttle_serial_py`)
    - **노드 구성**:
        - `speed_publisher`: 자율 목표 RPM 생성 → `/target_rpm_auto` (Int32)
        - `throttle_node`: Arduino 패킷 파싱 → `/throttle_data` (ThrottleData)
        - `rpm_mux`: 모드 선택 로직 (ESTOP→0, MANUAL→manual_rpm, AUTO→auto_rpm) → `/target_rpm` @ 100Hz
        - `can_speed_sender`: MCU CAN 통신 (50ms 주기)
    - **CAN 프로토콜** (Motor):
        - 핸드셰이크: MCU(0x1801D0EF) ↔ ROS(0x0C01EFD0)
        - 제어 프레임: 위상전류(±180A) + RPM + 모드(0x03) + life counter
        - 피드백: MCU data[7:6]에서 RPM 추출
    
    ### 3. ROS2 Steering Control (`steering_control`)
    - **노드 구성**:
        - `steering_control_node`: `/steering_command` (Float32, degrees) → CAN 위치 제어
        - `steering_feedback_node`: 엔코더 피드백 → `/encoder_angle` (Float32, degrees)
    - **CAN 프로토콜** (Steering):
        - Enable: ID 0x06000001, Data: `23 0D 20 01 00 00 00 00`
        - Position: ID 0x06000001, Data: `23 02 20 01 [32bit_position]`
        - 변환식: `x = -0.00125*y² + 3.635*y - 3.875`, `scaled = (x/360) * 10000`
        - Heartbeat: ID 0x07000001
    
    ### 4. CAN 인터페이스
    - **설정**: 250kbps, Extended ID (EFF)
    - **제어 주기**: Motor 50ms, Steering 실시간
    - **주요 이슈**: 
        - ID 0x06000001 충돌 위험 (steering_control vs position_control)
        - `/encoder_angle` 토픽 중복 발행 가능

## Safety Features

- **다중 안전 장치**:
    1. **하드웨어 레벨**:
        - ESTOP: 물리적 비상정지 버튼 → Arduino VCU → 즉시 모터 정지
        - ASMS: AUTO/MANUAL 스위치로 수동/자동 모드 즉시 전환
        - 브레이크 제어: Arduino 직접 제어로 하드웨어 레벨 안전 확보
    2. **소프트웨어 레벨**:
        - rpm_mux 노드: ESTOP 감지 시 target_rpm = 0 강제 설정
        - AEB 시스템: cone_labeling_k에서 빨간 콘 7개 초과 시 `/estop` 발행
        - 이상 감지: 센서 장애, 통신 두절 시 자동 안전 모드 전환
    3. **통신 보호**:
        - CAN 핸드셰이크: MCU와 50ms마다 상태 확인
        - Life counter: 통신 두절 감지 및 자동 정지
        - 시리얼 패킷 헤더(0xAA): 데이터 무결성 검증
    
- **실시간 모니터링 및 제약**: 
    - Arduino → ROS2: 100Hz 주기 상태 전송
    - ROS2 → MCU: 50ms 주기 제어 명령 (20Hz)
    - 제어 지연: 50ms 이내 응답 보장
    - 우선순위: 하드웨어 안전 신호 > 소프트웨어 제어 명령

---

## 📚 See Also
- **TOPIC_MIGRATION_GUIDE.md** - 토픽 마이그레이션 및 Control 브리지 구현 가이드

---

**작성일**: 2025-08-21  
**수정일**: 2025-08-21 (토픽 마이그레이션 및 구현 상태 업데이트)  
**작성자**: KAI Team / Claude Assistant