# TF Tree Migration Guide - KAI 자율주행 시스템

## 📌 Executive Summary

현재 KAI 자율주행 시스템의 TF(Transform) 트리 구조가 Perception과 Planning 파트 간 불일치로 인해 ROS2 컨벤션을 위반하고 있습니다. 이 문서는 현재 상황을 분석하고 표준 ROS2 TF 구조로의 마이그레이션 가이드를 제공합니다.

### 핵심 문제
- **Perception**: `map → odom → base_link` (✅ ROS 컨벤션 준수)
- **Planning**: `reference → base_link` (❌ ROS 컨벤션 위반)
- **불일치**: Planning의 `reference` 프레임이 Perception의 `map` 프레임과 동일한 역할이지만 다른 이름 사용

---

## ✅ 결정 사항 (좌표계·TF 발행 원칙)

- 표준 프레임: `map`(세계), `odom`(오도메트리), `base_link`(차량 기준, 후륜축 중심)
- 단일 소유권 원칙: TF 발행은 Perception에서 단일 책임으로 관리, Planning은 TF를 발행하지 않음
- 발행 위치(현재 단계)
  - map → odom: 정적 항등 변환. Perception EKF 런치에서 `static_transform_publisher`로 발행(SLAM 도입 전까지)
  - odom → base_link: 동적 변환. EKF(GPS+IMU fusion) 단독 발행
  - base_link → 센서들(LiDAR, GPS, IMU, Camera 등): 정적 변환. 가능하면 URDF + `robot_state_publisher`로 관리. URDF 부재 시 EKF 런치 내 정적으로 일괄 발행
- 이행 전략: Planning이 요구하는 `reference`는 단기 호환을 위해 `map ↔ reference` 항등변환을 추가하고, 중기에 Planning 전 노드의 프레임명을 파라미터화 후 `map/odom/base_link`로 통일
- 금지: `reference → base_link` 등 Planning 측 동적 TF 발행 금지(중복·충돌 방지)

## 🔍 현재 TF 구조 분석

### 1. Perception 파트 (ROS 컨벤션 준수)

#### TF 트리 구조
```
map (고정 세계 좌표계)
└── odom (오도메트리 좌표계)
    └── base_link (차량 중심)
        ├── os_sensor (Ouster LiDAR)
        ├── gps (GPS 안테나)
        └── imu_link (IMU 센서)
```

#### 주요 TF 발행 노드

| 노드/파일 | TF 발행 | 출처 |
|-----------|----------|------|
| **ekf_fusion_nocheon.launch.py** | `map → odom` (정적, identity, SLAM 전 임시) | `/Perception/INS/gps_imu_fusion/launch/ekf_fusion_nocheon.launch.py:110-117` |
| **EKF 노드** | `odom → base_link` (동적, EKF 출력) | EKF 융합 결과 기반 |
| **ekf_fusion_nocheon.launch.py** | `base_link → os_sensor` (정적) | `/Perception/INS/gps_imu_fusion/launch/ekf_fusion_nocheon.launch.py:121-134` |
| **ekf_fusion_nocheon.launch.py** | `base_link → gps` (정적) | `/Perception/INS/gps_imu_fusion/launch/ekf_fusion_nocheon.launch.py:138-151` |
| **ekf_fusion_nocheon.launch.py** | `base_link → imu_link` (정적) | `/Perception/INS/gps_imu_fusion/launch/ekf_fusion_nocheon.launch.py:155-168` |
| **dead_reckoning_node.py** | `map → base_link_*` (다양한 버전) | `/Perception/INS/dead_reckoning/dead_reckoning/dead_reckoning_node.py:605-646` |

> 권장: 센서 정적 변환은 차량 URDF에 정의하고 `robot_state_publisher`로 발행. 런치의 중복 정적 TF는 제거.

### 2. Planning 파트 (ROS 컨벤션 위반)

#### TF 트리 구조
```
reference (고정 세계 좌표계 - map과 동일 역할)
└── base_link (차량 중심)
    ├── gps (GPS 안테나)   # 명칭 정규화
    └── os_sensor (Ouster LiDAR)
```

#### 주요 TF 발행/사용 노드

| 노드/파일 | TF 작업 | 출처 |
|-----------|----------|------|
| **vehicle_tf_broadcaster.cpp** | `reference → base_link` 발행 (20Hz, 제거 예정) | `/Planning/gps_global_planner/src/vehicle_tf_broadcaster.cpp:94-125` |
| **vehicle_tf_broadcaster.cpp** | `base_link → {gps, os_sensor}` 발행 | `/Planning/gps_global_planner/src/vehicle_tf_broadcaster.cpp:128-159` | (명칭 정규화 예정)
| **classify_cones_by_side.cpp** | `reference ← os_sensor` 조회 | `/Planning/reference_path_classifier/src/classify_cones_by_side.cpp:98` |
| **cone_roi_publisher.py** | `reference → os_sensor` 조회 | `/Planning/gps_global_planner/scripts/cone_roi_publisher.py:140-141` |
| **reference_path_planning.py** | `reference ← base_link` 조회 | `/Planning/cones_no_color/scripts/reference_path_planning.py:78-81` |

### 3. Control 파트

**TF 사용 없음** - Control 패키지들은 TF를 전혀 사용하지 않고 순수 토픽 기반으로 작동합니다.

---

## ⚠️ 발견된 문제점

### 1. 프레임 이름 불일치
- Perception: `map` 사용
- Planning: `reference` 사용
- 동일한 의미(고정 세계 좌표계)이지만 다른 이름

### 2. 중간 프레임 누락
- Planning에서 `odom` 프레임 없이 직접 `reference → base_link` 연결
- ROS REP-105 표준 위반

### 3. 중복 TF 발행 위험
- Perception EKF: `odom → base_link` 발행
- Planning vehicle_tf_broadcaster: `reference → base_link` 발행
- 동시 실행 시 충돌 가능성

### 4. 프레임 의존성 하드코딩
- 많은 노드들이 "reference" 프레임명을 하드코딩
- 유연성 부족

---

## 🎯 목표 TF 구조 (ROS REP-105 준수)

```
map (고정 세계 좌표계)
└── odom (오도메트리 좌표계)
    └── base_link (차량 중심)
        ├── os_sensor (LiDAR)
        ├── gps (GPS 안테나)  
        └── imu_link (IMU)
```

### 프레임 역할 정의
- **map**: 고정된 세계 좌표계, 드리프트 없음
- **odom**: 연속적이지만 드리프트 있는 오도메트리 좌표계
- **base_link**: 차량 기준 좌표계 (후륜축 중심)

### 소유권 매트릭스
- map → odom: Perception(현재 정적 항등, 추후 Localization/SLAM이 소유)
- odom → base_link: Perception(EKF) 단독 발행
- base_link → 센서들: URDF + `robot_state_publisher`(권장) 또는 Perception 런치의 정적 TF
- Planning: TF 발행 없음, TF 조회만 수행

---

## 📋 마이그레이션 계획

### Phase 1: 호환성 레이어 추가 (단기)

#### 1.1 Static Transform Publisher 추가
```bash
# reference → map 정적 변환 발행 (identity transform)
ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 map reference
```

#### 1.2 Launch 파일 수정 지침
- Planning 런치에는 TF 발행을 추가하지 않음(단일책임 원칙). 호환 레이어(`map↔reference` 항등)는 Perception 측에서 관리하거나 공용 bringup에서만 제공

### Phase 2: Planning 코드 수정 (중기)

#### 2.1 Planning의 TF 발행 제거/비활성화

- `gps_global_planner`의 `vehicle_tf_broadcaster`에서 TF 발행 로직 제거 또는 런치에서 노드 자체 제거
- 디버깅 필요 시에도 `publish_tf:=false`를 기본값으로 두고 런치에서는 비활성화
- 동적 TF는 EKF가 단독 발행하며, Planning은 조회만 수행

#### 2.2 파라미터화를 통한 점진적 마이그레이션

**vehicle_tf_broadcaster.cpp 개선(발행 기능 유지 시 진단용에 한함)**:
```cpp
// 파라미터 추가
this->declare_parameter<std::string>("parent_frame", "odom");  // 기본값 odom
this->declare_parameter<std::string>("child_frame", "base_link");

// TF 발행 부분
std::string parent_frame = this->get_parameter("parent_frame").as_string();
std::string child_frame = this->get_parameter("child_frame").as_string();

t.header.frame_id = parent_frame;
t.child_frame_id = child_frame;
```

#### 2.3 프레임 참조 수정

모든 노드 프레임명을 파라미터화(`global_frame`, `odom_frame`, `base_link_frame`)하고 기본값을 `map/odom/base_link`로 통일. 기존 하드코딩된 "reference"는 "map"으로 변경(Planning의 글로벌 기준은 반드시 `map`):

| 파일 | 라인 | 변경 사항 |
|------|------|-----------|
| `classify_cones_by_side.cpp` | 98 | `"reference"` → `"map"` |
| `classify_cones_by_side.py` | 91 | `"reference"` → `"map"` |
| `cone_roi_publisher.py` | 140 | `"reference"` → `"map"` |
| `reference_path_planning.py` | 79 | `"reference"` → `"map"` |
| `status_colored_path_publisher.cpp` | 114 | `"reference"` → `"map"` |
| `local_cartesian_path_publisher.cpp` | 152 | `"reference"` → `"map"` |

> 권장 파라미터 키: `global_frame: map`, `odom_frame: odom`, `base_link_frame: base_link`

### Phase 3: TF 발행 통합 (장기)

#### 3.1 중복 제거
- Planning의 `vehicle_tf_broadcaster` 삭제(또는 TF 비활성화 유지)
- Perception(EKF/Localization)이 모든 TF 발행 담당

#### 3.2 새로운 TF 관리 노드 생성 (선택사항)
```python
#!/usr/bin/env python3
"""
unified_tf_manager.py
통합 TF 관리 노드
"""
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped

class UnifiedTFManager(Node):
    def __init__(self):
        super().__init__('unified_tf_manager')
        
        # 파라미터
        self.declare_parameter('use_ekf_odometry', True)
        self.declare_parameter('publish_map_to_odom', True)
        
        # TF 브로드캐스터
        self.tf_broadcaster = TransformBroadcaster(self)
        
        # 구독자
        if self.get_parameter('use_ekf_odometry').value:
            self.create_subscription(
                Odometry,
                '/odometry/filtered',
                self.ekf_callback,
                10
            )
        
        # map → odom 정적 변환 (선택적)
        if self.get_parameter('publish_map_to_odom').value:
            self.create_timer(1.0, self.publish_map_to_odom)
    
    def ekf_callback(self, msg):
        # EKF 출력을 사용하여 odom → base_link 발행
        t = TransformStamped()
        t.header = msg.header
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.translation.z = msg.pose.pose.position.z
        t.transform.rotation = msg.pose.pose.orientation
        
        self.tf_broadcaster.sendTransform(t)
    
    def publish_map_to_odom(self):
        # map → odom 정적 변환 (현재는 identity)
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'map'
        t.child_frame_id = 'odom'
        # Identity transform
        t.transform.rotation.w = 1.0
        
        self.tf_broadcaster.sendTransform(t)

def main(args=None):
    rclpy.init(args=args)
    node = UnifiedTFManager()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
```

---

## 🧪 테스트 계획

### 1. 단위 테스트
```bash
# TF 트리 확인
ros2 run tf2_tools view_frames

# 특정 변환 확인
ros2 run tf2_ros tf2_echo map base_link
ros2 run tf2_ros tf2_echo odom base_link

# TF 모니터링
ros2 run tf2_ros tf2_monitor
```

### 2. 통합 테스트
```bash
# Phase 1 테스트 (호환성 레이어)
ros2 launch perception ekf_fusion.launch.py &
ros2 launch planning gps_global_planner.launch.py &
ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 map reference &

# TF 연결성 확인
ros2 topic echo /tf --once
```

### 3. 검증 항목
- [ ] map → odom → base_link 단일 체인 확인(중복 간선 없음)
- [ ] reference 사용 노드가 호환 레이어에서 정상 동작(단기)
- [ ] Planning 측 TF 발행 완전 제거(중기)
- [ ] 모든 센서 프레임 접근 가능(URDF 또는 정적 TF)

---

## 📊 영향 분석

### 영향받는 패키지

#### 높은 영향도
- `gps_global_planner` - vehicle_tf_broadcaster 수정 필요
- `reference_path_classifier` - 프레임 이름 변경 필요
- `cones_no_color` - 프레임 이름 변경 필요

#### 중간 영향도
- `cone_labeling_yb` - 프레임 참조 확인 필요
- `cone_labeling_k` - os_sensor 프레임 의존성

#### 낮은 영향도
- `line_optimizer` - os_sensor 프레임만 사용
- Control 패키지들 - TF 미사용

---

## 🚀 구현 로드맵

### Week 1-2: 분석 및 계획
- [x] 현재 TF 구조 분석
- [x] 문제점 식별
- [ ] 상세 마이그레이션 계획 수립

### Week 3-4: Phase 1 구현
- [ ] 호환성 레이어 추가
- [ ] 테스트 환경 구축
- [ ] 기본 동작 검증

### Week 5-6: Phase 2 구현  
- [ ] Planning 코드 파라미터화 및 프레임명 통일
- [ ] Planning 측 TF 발행 제거
- [ ] 통합 테스트

### Week 7-8: Phase 3 구현
- [ ] TF 발행 통합
- [ ] 최적화
- [ ] 문서화

---

## 📝 참고 자료

### ROS2 표준 문서
- [REP-105: Coordinate Frames for Mobile Platforms](https://www.ros.org/reps/rep-0105.html)
- [REP-103: Standard Units of Measure and Coordinate Conventions](https://www.ros.org/reps/rep-0103.html)

### 관련 파일 목록
- Perception TF 설정: `/Perception/INS/gps_imu_fusion/launch/ekf_fusion_nocheon.launch.py`
- Planning TF 발행: `/Planning/gps_global_planner/src/vehicle_tf_broadcaster.cpp`
- TF 사용 노드들: 위 표 참조

### 추가 권고
- 차량 URDF를 도입하여 센서 정적 TF를 일원화하고 `robot_state_publisher` 사용
- `robot_localization` 사용 시 EKF는 `publish_tf: true`로 `odom → base_link`만 발행, `map → odom`은 Localization 또는 임시 정적 TF가 담당

---

## ⚠️ 주의사항

1. **동시 실행 금지**: 마이그레이션 중 기존 시스템과 새 시스템 동시 실행 금지
2. **백업 필수**: 모든 수정 전 원본 파일 백업
3. **단계적 적용**: 한 번에 모든 변경 적용 금지, 단계별 검증 필수
4. **팀 공지**: 변경 사항 사전 공지 및 조율 필수

---

**작성일**: 2025-08-23  
**작성자**: KAI Team / kgm 브랜치  
**버전**: 1.0.0