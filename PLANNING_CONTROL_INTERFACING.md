## 🔴 Planning-Control Interface Gap (상세 구현 가이드)

### ⚠️ 구현 상태 요약
- **상세 구현 가이드**: TOPIC_MIGRATION_GUIDE.md 참조
- **브리지 노드 코드**: 완전한 구현 코드 제공됨
- **패키지 구조**: planning_control_bridge 패키지 템플릿 제공
- **작업 우선순위**: Phase별 구현 순서 정의됨

### 📊 현재 인터페이스 불일치 상황 (2025-08-23 분석)

| 기능 | Planning 출력 | Control 입력 | 갭 분석 | 코드 위치 |
|------|--------------|-------------|---------|-----------| 
| **속도 제어** | `/desired_speed_profile`<br>(Float32MultiArray, m/s 배열) | `/target_rpm_auto`<br>(Int32, 단일 RPM) | ❌ 연결 안됨<br>배열→단일값 변환 필요<br>m/s→RPM 변환 필요 | 출력: `cone_labeling_yb/src/speed_planning.cpp:40-41`<br>입력: `throttle_serial_py/rpm_mux.py:21` |
| **조향 제어** | `/local_planned_path`<br>(Path, 경로 좌표) | `/steering_command`<br>(Float32, degrees) | ❌ 연결 안됨<br>Pure Pursuit 필요 | 출력: `cone_labeling_yb/src/midpoint_bspline_interpolator.cpp:28`<br>`cones_no_color/scripts/reference_path_planning.py:48`<br>입력: `steering_control/src/steering_control_node.cpp:19-23` |
| **긴급정지** | `/estop` (UInt8, 0/1)<br>`/stop_node` (Int32, 0/1) | `throttle_data.estop`<br>(하드웨어 신호) | ⚠️ 부분 연결<br>통합 로직 필요 | 출력: `cone_labeling_k/potential_field.py:82`<br>`cone_labeling_yb/src/cone_classifier.cpp:62`<br>입력: `throttle_serial_py/rpm_mux.py:19` |
| **속도 피드백** | m/s 기대 | `/current_speed`<br>(Int32, RPM) | ❌ 단위 불일치<br>RPM→m/s 변환 필요 | 출력: `motor_control_cpp/src/can_speed_receiver.cpp` |

### 🔧 필요한 브릿지 노드 상세 명세

#### 1. speed_profile_to_rpm_bridge (최우선 구현)
```python
class SpeedProfileToRPMBridge:
    """속도 프로파일을 단일 RPM 명령으로 변환
    
    작업 파일 위치:
    - 생성 위치: Control/planning_control_bridge/scripts/
    - 연동 대상 (입력): Planning/cone_labeling_yb/src/speed_planning.cpp
    - 연동 대상 (출력): Control/throttle_serial_py/rpm_mux.py
    """
    
    # 입력 토픽
    - /local_planned_path (Path) - 경로 좌표
    - /desired_speed_profile (Float32MultiArray) - 각 경로점 속도
    - /odometry/filtered (Odometry) - 현재 차량 위치
    
    # 출력 토픽
    - /target_rpm_auto (Int32) - 목표 RPM
    
    # 변환 공식 (검증된 차량 파라미터)
    wheel_radius = 0.235  # m (타이어 반경)
    gear_ratio = 4.60     # 기어비
    rpm = (speed_mps * 60) / (2 * π * wheel_radius) * gear_ratio
    
    # 핵심 로직
    1. 현재 차량 위치에서 가장 가까운 경로점 찾기
    2. Look-ahead 거리(2.0m + 0.1*v)만큼 앞선 점의 속도 선택
    3. m/s → RPM 변환 (0 ≤ RPM ≤ 2000 제한)
    4. 20Hz 주기로 발행
```

#### 2. pure_pursuit_controller (두 번째 우선순위)
```python
class PurePursuitController:
    """경로를 조향 명령으로 변환
    
    작업 파일 위치:
    - 생성 위치: Control/planning_control_bridge/scripts/
    - 연동 대상 (입력): Planning/cones_no_color/scripts/reference_path_planning.py
                       Planning/cone_labeling_yb/src/midpoint_bspline_interpolator.cpp
    - 연동 대상 (출력): Control/steering_control/src/steering_control_node.cpp
    """
    
    # 입력 토픽
    - /local_planned_path (Path) - 목표 경로
    - /odometry/filtered (Odometry) - 현재 위치와 속도
    - /current_speed (Int32) - 현재 속도 (RPM, 옵션)
    
    # 출력 토픽
    - /steering_command (Float32) - 목표 조향각 (degrees)
    
    # 파라미터 (튜닝 필요)
    - look_ahead_base: 2.0  # 기본 전방주시 거리 (m)
    - look_ahead_gain: 0.1  # 속도 비례 계수
    - wheelbase: 2.8  # 축거 (m)
    - max_steering_angle: 30.0  # 최대 조향각 (degrees)
    
    # 핵심 알고리즘
    1. Look-ahead 거리 계산: L = look_ahead_base + look_ahead_gain * v
    2. 목표점 선택: 경로상 L 거리의 점
    3. 조향각 계산: δ = atan2(2 * wheelbase * sin(α), L)
       where α = 목표점까지의 상대 각도
    4. 제한: -max_steering_angle ≤ δ ≤ max_steering_angle
```

#### 3. estop_integrator (세 번째 우선순위)
```python
class EstopIntegrator:
    """Planning과 Control의 ESTOP 통합
    
    작업 파일 위치:
    - 생성 위치: Control/planning_control_bridge/scripts/
    - 연동 대상 (입력): Planning/cone_labeling_k/potential_field.py
                       Planning/cone_labeling_yb/src/cone_classifier.cpp
                       Control/throttle_serial_py/throttle_node.py
    - 연동 대상 (출력): Control/throttle_serial_py/rpm_mux.py
    """
    
    # 입력 토픽
    - /estop (UInt8) - Planning에서 (cone_labeling_k)
    - /stop_node (Int32) - Planning에서 (cone_labeling_yb)
    - /throttle_data (ThrottleData) - Arduino에서
    
    # 출력 토픽
    - /integrated_estop (Bool) - 통합 긴급정지 신호
    - /target_rpm_override (Int32) - 강제 0 RPM
    
    # 로직
    if software_estop_k or software_estop_yb or hardware_estop:
        publish_rpm_override(0)
        publish_integrated_estop(True)
        log_warning("ESTOP activated from: {source}")
```

#### 4. speed_feedback_converter (네 번째 우선순위)
```python
class SpeedFeedbackConverter:
    """RPM을 m/s로 변환하여 Planning에 피드백
    
    작업 파일 위치:
    - 생성 위치: Control/planning_control_bridge/scripts/
    - 연동 대상 (입력): Control/motor_control_cpp/src/can_speed_receiver.cpp
    - 연동 대상 (출력): Planning 패키지들의 속도 피드백 입력
    """
    
    # 입력 토픽
    - /current_speed (Int32) - 현재 RPM
    
    # 출력 토픽
    - /vehicle/speed_mps (Float32) - 현재 속도 (m/s)
    - /vehicle/speed_kmh (Float32) - 현재 속도 (km/h)
    
    # 변환 공식 (역변환)
    wheel_radius = 0.235  # m
    gear_ratio = 4.60
    speed_mps = (rpm / 60) * (2 * π * wheel_radius) / gear_ratio
    speed_kmh = speed_mps * 3.6
```

### 📋 구현 우선순위 및 단계별 체크리스트

#### 🟥 Phase 1: 최소 동작 구현 (Day 1 - 내일 오전)
- [ ] **planning_control_bridge 패키지 생성**
  ```bash
  cd ~/ROS2_Workspace/KAI_ws/src/Control
  mkdir -p planning_control_bridge/scripts
  mkdir -p planning_control_bridge/launch
  ```

- [ ] **speed_profile_to_rpm_bridge.py 구현**
  - 위치: `Control/planning_control_bridge/scripts/`
  - 테스트: `/desired_speed_profile` 토픽 수신 확인
  - 테스트: `/target_rpm_auto` 토픽 발행 확인
  - 검증: RPM 값이 0-2000 범위 내인지 확인
  - **연동 테스트 순서**:
    1. `cone_labeling_yb` 노드 실행 (speed_planning 활성화)
    2. bridge 노드 실행
    3. `rpm_mux` 노드가 `/target_rpm_auto` 수신 확인
    4. `/target_rpm` 최종 출력 확인

- [ ] **수동 조향 모드 유지**
  - `/steering_command`에 0.0 발행하거나
  - Arduino ASMS 스위치를 Manual 모드로 설정

#### 🟨 Phase 2: 조향 제어 구현 (Day 1 - 내일 오후)
- [ ] **pure_pursuit_controller.py 구현**
  - 위치: `Control/planning_control_bridge/scripts/`
  - Look-ahead 거리 동적 조정 로직
  - 차량 파라미터: wheelbase=1.3m
  - **시뮬레이션 테스트**:
    1. 고정 경로로 테스트 (직선 → 곡선)
    2. 조향각 출력 범위 확인 (-30° ~ +30°)
    3. Look-ahead 거리 변화 로깅

- [ ] **조향 CAN 통신 확인**
  - `steering_control_node` 동작 확인
  - 엔코더 피드백 수신 확인 (`/encoder_angle`)

#### 🟩 Phase 3: 통합 테스트 (Day 2)
- [ ] **estop_integrator.py 구현**
  - 다중 ESTOP 소스 통합
  - 우선순위: 하드웨어 > 소프트웨어
  - 로깅 시스템 구축

- [ ] **speed_feedback_converter.py 구현**
  - RPM → m/s 변환
  - Planning 패키지로 피드백

- [ ] **Launch 파일 작성**
  ```python
  # planning_control_bridge.launch.py
  def generate_launch_description():
      return LaunchDescription([
          Node(package='planning_control_bridge',
               executable='speed_profile_to_rpm_bridge.py'),
          Node(package='planning_control_bridge',
               executable='pure_pursuit_controller.py'),
          Node(package='planning_control_bridge',
               executable='estop_integrator.py'),
          Node(package='planning_control_bridge',
               executable='speed_feedback_converter.py'),
      ])
  ```

#### 🟦 Phase 4: 파라미터 튜닝 (Day 3)
- [ ] **Pure Pursuit 튜닝**
  - Look-ahead 거리 최적화
  - 저속/고속 구간별 파라미터
  
- [ ] **속도 프로파일 튜닝**
  - 가속/감속 프로파일 조정
  - 곡률 기반 속도 제한

- [ ] **통합 시스템 테스트**
  - 전체 파이프라인 연동
  - 비상정지 시나리오 테스트

### 🔌 시스템 데이터 흐름도

```mermaid
graph TD
    %% Planning Side
    subgraph Planning
        A[cone_labeling_yb<br/>speed_planning.cpp] --> B[/desired_speed_profile<br/>Float32MultiArray/]
        C[midpoint_bspline_interpolator.cpp] --> D[/local_planned_path<br/>Path/]
        E[cone_classifier.cpp] --> F[/stop_node<br/>Int32/]
        G[potential_field.py] --> H[/estop<br/>UInt8/]
    end
    
    %% Bridge Layer
    subgraph Bridge["🌉 planning_control_bridge"]
        B --> I[speed_profile_to_rpm_bridge]
        D --> J[pure_pursuit_controller]
        F --> K[estop_integrator]
        H --> K
        L[speed_feedback_converter]
    end
    
    %% Control Side
    subgraph Control
        I --> M[/target_rpm_auto<br/>Int32/]
        J --> N[/steering_command<br/>Float32/]
        K --> O[/integrated_estop<br/>Bool/]
        M --> P[rpm_mux.py]
        N --> Q[steering_control_node.cpp]
        O --> P
        R[/current_speed<br/>Int32/] --> L
        L --> S[/vehicle/speed_mps<br/>Float32/]
    end
    
    %% Hardware
    subgraph Hardware
        P --> T[CAN Bus<br/>Motor Controller]
        Q --> U[CAN Bus<br/>Steering Controller]
        V[Arduino VCU] --> W[throttle_data]
        W --> P
    end
```

### 🚨 주의사항 및 Known Issues

#### 현재 확인된 문제점
1. **토픽 이름 불일치**
   - Planning 일부는 `/sorted_cones_time` 사용 (마이그레이션 중)
   - Control의 `target_rpm` vs `/target_rpm_auto` 혼용
   
2. **CAN ID 충돌 위험**
   - steering_control과 position_control이 동일 ID 사용 (0x06000001)
   - 동시 실행 시 충돌 가능

3. **단위 변환 오류 가능성**
   - wheel_radius, gear_ratio 값 실차 검증 필요
   - 조향각 변환 공식 캘리브레이션 필요

4. **타이밍 이슈**
   - Planning: 10-50Hz 가변
   - Control: 20Hz (CAN은 50ms 주기)
   - 동기화 메커니즘 없음

#### 디버깅 도구
```bash
# 토픽 모니터링
ros2 topic echo /desired_speed_profile
ros2 topic echo /target_rpm_auto
ros2 topic echo /local_planned_path
ros2 topic echo /steering_command

# 주파수 확인
ros2 topic hz /desired_speed_profile
ros2 topic hz /target_rpm_auto

# 브리지 로그 확인
ros2 run planning_control_bridge speed_profile_to_rpm_bridge.py --ros-args --log-level debug
```

### 📝 테스트 시나리오

#### Scenario 1: 직선 주행 테스트
1. GPS 경로: 직선 100m
2. 목표 속도: 5 m/s (일정)
3. 확인 사항:
   - RPM 일정 유지 (약 900 RPM)
   - 조향각 0° 유지

#### Scenario 2: 곡선 주행 테스트
1. GPS 경로: 반경 20m 원형
2. 목표 속도: 3 m/s
3. 확인 사항:
   - 속도 프로파일 추종
   - 조향각 연속성
   - Look-ahead 포인트 추적

#### Scenario 3: 긴급정지 테스트
1. 정상 주행 중 빨간 콘 배치
2. ESTOP 신호 확인
3. 확인 사항:
   - 즉시 RPM = 0
   - 하드웨어 브레이크 작동
   - 복구 시퀀스

### 📚 참고 자료
- **TOPIC_MIGRATION_GUIDE.md** - 전체 브리지 구현 코드
- **pipeline.md** - 시스템 전체 아키텍처
- **Control/README.md** - Control 패키지 상세 명세
- **Planning/README.md** - Planning 패키지 상세 명세

---

**작성일**: 2025-08-21  
**수정일**: 2025-08-23 (코드 위치 분석 및 구현 순서 구체화)  
**작성자**: KAI Team / Claude Assistant