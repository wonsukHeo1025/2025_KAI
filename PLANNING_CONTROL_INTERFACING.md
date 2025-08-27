## 🔴 Planning-Control Interface Gap (상세 구현 가이드)

### ⚠️ 구현 상태 요약 (2025-08-23 업데이트)
- **Pure Pursuit 노드**: ✅ 구현 완료 및 수정됨 (`pure_pursuit_yb` 패키지)
- **브리지 노드 코드**: 부분 구현 필요 (속도 변환 브리지 미구현)
- **패키지 구조**: planning_control_bridge 패키지 템플릿 제공
- **작업 우선순위**: Phase별 구현 순서 정의됨

### 📊 현재 인터페이스 상태 (2025-08-23 업데이트)

| 기능 | Planning 출력 | Control 입력 | 갭 분석 | 코드 위치 |
|------|--------------|-------------|---------|-----------| 
| **속도 제어** | `/desired_speed_profile`<br>(Float32MultiArray, m/s 배열)<br>`/speed` (Float32, m/s) | `/target_rpm_auto`<br>(Int32, 단일 RPM) | ⚠️ 부분 연결<br>Pure Pursuit이 `/speed` 발행<br>m/s→RPM 변환 브리지 필요 | 출력: `pure_pursuit_yb/src/pure_pursuit.cpp:62`<br>`cone_labeling_yb/src/speed_planning.cpp:40-41`<br>입력: `throttle_serial_py/rpm_mux.py:21` |
| **조향 제어** | `/local_planned_path`<br>(Path, 경로 좌표) | `/steering_command`<br>(Float32, degrees) | ✅ 연결됨<br>Pure Pursuit 구현 완료 | 출력: `pure_pursuit_yb/src/pure_pursuit.cpp:61`<br>`cone_labeling_yb/src/midpoint_bspline_interpolator.cpp:28`<br>입력: `steering_control/src/steering_control_node.cpp:19-23` |
| **긴급정지** | `/estop` (UInt8, 0/1)<br>`/stop_node` (Int32, 0/1) | `throttle_data.estop`<br>(하드웨어 신호) | ⚠️ 부분 연결<br>통합 로직 필요 | 출력: `cone_labeling_k/potential_field.py:82`<br>`cone_labeling_yb/src/cone_classifier.cpp:62`<br>입력: `throttle_serial_py/rpm_mux.py:19` |
| **속도 피드백** | m/s 기대 | `/current_speed`<br>(Int32, RPM) | ❌ 단위 불일치<br>RPM→m/s 변환 필요 | 출력: `motor_control_cpp/src/can_speed_receiver.cpp` |

### 🔧 필요한 브릿지 노드 상세 명세

#### 1. speed_to_rpm_bridge (최우선 구현) 
```python
class SpeedToRPMBridge:
    """Pure Pursuit의 속도 출력을 RPM으로 변환
    
    작업 파일 위치:
    - 생성 위치: Control/planning_control_bridge/scripts/
    - 연동 대상 (입력): Planning/pure_pursuit_yb/src/pure_pursuit.cpp
    - 연동 대상 (출력): Control/throttle_serial_py/rpm_mux.py
    """
    
    # 입력 토픽
    - /speed (Float32) - Pure Pursuit에서 출력하는 m/s 속도
    
    # 출력 토픽
    - /target_rpm_auto (Int32) - 목표 RPM
    
    # 변환 공식 (검증된 차량 파라미터)
    wheel_radius = 0.235  # m (타이어 반경)
    gear_ratio = 4.60     # 기어비
    rpm = (speed_mps * 60) / (2 * π * wheel_radius) * gear_ratio
    
    # 핵심 로직 (단순 변환)
    1. /speed 토픽 수신
    2. m/s → RPM 변환 (0 ≤ RPM ≤ 2000 제한)
    3. /target_rpm_auto 토픽 발행
```

#### 2. ✅ pure_pursuit_controller (구현 완료)
```cpp
// 이미 구현됨: Planning/pure_pursuit_yb/src/pure_pursuit.cpp
class PurePursuit {
    """경로를 조향 명령으로 변환 - C++로 구현 완료
    
    구현 위치:
    - 위치: Planning/pure_pursuit_yb/src/pure_pursuit.cpp
    - 패키지: pure_pursuit
    - 실행: ros2 launch pure_pursuit pure_pursuit.launch.py
    """
    
    # 입력 토픽
    - /local_planned_path (Path) - 목표 경로
    - /desired_speed_profile (Float32MultiArray) - 속도 프로파일
    - TF: base_link ← → path frame
    
    # 출력 토픽
    - /steering_command (Float32) - 목표 조향각 (degrees)
    - /speed (Float32) - 목표 속도 (m/s)
    - /lookahead_point_marker (Marker) - 시각화용
    
    # 파라미터 (config/pure_pursuit_params.yaml)
    - wheelbase: 1.3  # 축거 (m) - 수정됨
    - lookahead_distance: 4.5  # 전방주시 거리 (m)
    - control_frequency: 30  # 제어 주파수 (Hz)
    
    # 핵심 알고리즘 (구현 완료)
    1. TF를 사용한 경로 좌표 변환
    2. Look-ahead 거리 기반 목표점 선택
    3. Pure Pursuit 조향각 계산
    4. 현재 위치 기준 속도 선택 (closest_idx)
}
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

#### ✅ Phase 0: Pure Pursuit 구현 (완료 - 2025-08-23)
- [x] **pure_pursuit 노드 구현 및 수정**
  - 위치: `Planning/pure_pursuit_yb/src/pure_pursuit.cpp`
  - 토픽명 수정: `/steering_angle` → `/steering_command`
  - wheelbase 수정: 2.6m → 1.3m
  - 속도 선택: 현재 위치 기준 (closest_idx)
  - 에러 처리: target point 없을 때 0 명령 발행

#### 🟥 Phase 1: 속도 변환 브리지 구현 (최우선)
- [ ] **planning_control_bridge 패키지 생성**
  ```bash
  cd ~/ROS2_Workspace/KAI_ws/src/Control
  mkdir -p planning_control_bridge/scripts
  mkdir -p planning_control_bridge/launch
  ```

- [ ] **speed_to_rpm_bridge.py 구현**
  - 위치: `Control/planning_control_bridge/scripts/`
  - 입력: `/speed` (Float32, m/s) - Pure Pursuit 출력
  - 출력: `/target_rpm_auto` (Int32, RPM)
  - 변환 공식: `rpm = (speed_mps * 60) / (2 * π * 0.235) * 4.60`
  - **연동 테스트 순서**:
    1. `pure_pursuit` 노드 실행
    2. bridge 노드 실행
    3. `rpm_mux` 노드가 `/target_rpm_auto` 수신 확인
    4. `/target_rpm` 최종 출력 확인

#### 🟨 Phase 2: 통합 테스트 (Day 1 - 오후)
- [ ] **전체 파이프라인 테스트**
  - Planning 노드들 실행 (인지 → 판단)
  - `pure_pursuit` 실행
  - `speed_to_rpm_bridge` 실행
  - Control 노드들 확인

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
**수정일**: 2025-08-23 (Pure Pursuit 구현 완료 및 현재 상태 반영)  
**작성자**: KAI Team / Claude Assistant