# 2024 Autorace

![ROS Noetic](https://img.shields.io/badge/ROS-Noetic-22314E?style=flat-square&logo=ros&logoColor=white)
![Python](https://img.shields.io/badge/Python-3776AB?style=flat-square&logo=python&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-5C3EE8?style=flat-square&logo=opencv&logoColor=white)
![Result](https://img.shields.io/badge/COSS%20%ED%98%91%EC%9D%98%ED%9A%8C%EC%9E%A5%EC%83%81-4th%20of%2020-FFB000?style=flat-square)

Co-Show 2024 Autorace 1/10 Scale 자율주행 경진대회 출전 코드입니다.
카메라 슬라이딩 윈도우로 차선을 따라가고, LiDAR 로 라바콘·장애물·차단기·로터리를, AR 마커로 차선 선택 미션을 처리합니다.
맵·측위 없이 센서 이벤트에 반응하는 우선순위 상태기계 하나가 Ackermann 조향·속도를 결정합니다.

**결과:** COSS 협의회장상 (20팀 중 4위) · [전자신문 기사](https://www.etnews.com/20241125000390)

## System overview

센서 → 인지 노드 → `main_20.py` → 구동까지의 흐름입니다. 노드와 토픽은 `scale_total_launch.launch` 기준입니다.

```mermaid
flowchart LR
    subgraph Sensors
        CAM["USB 카메라<br/>640×480 어안"]
        LIDAR["RPLIDAR"]
    end
    CAM --> PROC["usb_cam + image_proc"]
    CAM --> ALVAR["ar_track_alvar"]
    LIDAR -->|/scan| DET["my_detect_obs.py<br/>섹터링 · 차단기 · 로터리"]
    LIDAR -->|/scan| OBS["obstacle_detector"]
    OBS -->|/raw_obstacles| RABA["rabacon_drive.py<br/>라바콘 좌우 분리"]
    ALVAR -->|/ar_pose_marker| SIGN["child_sign.py"]
    PROC -->|"/usb_cam/image_rect_color/compressed"| MAIN
    DET -->|"lidar_warning · static_or_dynamic<br/>light_obj · right_obj<br/>blocker_status · rotary_left/right"| MAIN
    RABA -->|rabacon_drive| MAIN
    SIGN -->|sign_id| MAIN
    subgraph MAIN["main_20.py (60 Hz)"]
        SW["SlideWindow<br/>버드아이 → 차선 중심"] --> FSM["우선순위 상태기계"] --> PID["PID 조향 · 속도"]
    end
    PID -->|"AckermannDriveStamped<br/>nav_0"| MUX["racecar<br/>ackermann_cmd_mux"]
    MUX --> VESC["VESC → 모터 · 서보"]
```

## Folder structure

```
Autorace-COShow/
├── .rosinstall                        벤더 ROS 패키지 10개 (wstool 로 받음)
├── LICENSE-NOTES.md                   벤더 패키지 라이선스 현황
└── src/
    ├── daecar/                        주력 패키지 (2024 재작업본)
    │   ├── launch/
    │   │   ├── scale_total_launch.launch     대회 실행 (전체 노드 + 외부 드라이버)
    │   │   ├── scale_total_launch12.launch   main_20 만 띄우는 디버그판
    │   │   └── daecar.launch
    │   └── scripts/
    │       ├── main_20.py             진입점: 우선순위 상태기계 + PID
    │       ├── SlideWindow.py         버드아이 변환 + 슬라이딩 윈도우 차선 검출
    │       ├── my_detect_obs.py       LiDAR 섹터링 · 장애물 · 차단기 · 로터리
    │       ├── my_detect_obs 11.22 대구 최종.py   대구 최종 주행본 (보존용)
    │       ├── rabacon_drive.py       라바콘 슬라럼 조향값
    │       ├── child_sign.py          AR 마커 ID → sign_id
    │       ├── HSV.py, HSVtest.py     HSV 임계값 튜너 · 적색 구간 검출
    │       └── camerasetting.py
    ├── limo_marker/                   AR 마커 실습 (launch 8개 · scripts 3개)
    └── wego/                          텔레옵 · rviz 센서 뷰 (launch 2개)
```

## Hardware

| 항목 | 값 |
|---|---|
| 구동 | `AckermannDriveStamped` |
| LiDAR | Slamtec RPLIDAR (2D, `/scan`) |
| 카메라 | USB 카메라 640×480, **어안(equidistant) Calibration** |
| IMU | Razor 9-DoF |
| 온보드 PC | Intel NUC11, ROS 1 Noetic |

## Packages

| 패키지 | 역할 |
|---|---|
| **`daecar`** | 2024년 재작업본, 주력. 진입점은 `scripts/main_20.py` |
| `wego` | 텔레옵 + rviz 센서 뷰 |
| `limo_marker` | AR 마커 실습 8단계 (구독 → 정지 → 거리 → 각도 → ID → 추종 → 통합) |

### `daecar` 내부 구성

| 파일 | 역할 |
|---|---|
| `scripts/SlideWindow.py` | 버드아이 뷰 변환 → 히스토그램 피크 → **30윈도우 슬라이딩 차선 탐색** → polyfit → 차선 중심 |
| `scripts/HSV.py`, `HSVtest.py` | HSV 임계값 튜너. 흰 차선 `[0,0,140]`, 적색 구간 면적비(`red_area_ratio`) 검출 |
| `scripts/my_detect_obs.py` | `/scan` 각도 섹터링 → `lidar_warning`, `static_or_dynamic`, `light_obj`, `right_obj`, 차단기 검출(`blocker_status`, 3프레임 디바운스) |
| `scripts/rabacon_drive.py` | `obstacle_detector` 의 `/raw_obstacles` 원형 군집을 좌우 ±1.2m 로 분리 → 라바콘 슬라럼 조향값 발행 |
| `scripts/child_sign.py` | `/ar_pose_marker` (ar_track_alvar) 구독 → `sign_id` 발행. 마커 ID 로 차선 선택 |
| `scripts/main_20.py` | 진입점. 미션 플래그 기반 우선순위 상태기계 + PID 조향 |

측위(localization) 모듈은 없습니다. SLAM 도 odom 융합도 맵도 쓰지 않는 **순수 반응형** 구조입니다.

## ROS topics

세 패키지의 `rospy.Publisher` / `rospy.Subscriber` 중 주석 처리되지 않은 것만 모았습니다. `wego` 는 launch · rviz 설정만 있고 Python 노드가 없습니다.

| 토픽 | 메시지 타입 | Publisher | Subscriber |
|---|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | RPLIDAR 드라이버 (외부) | `daecar/my_detect_obs.py` |
| `/raw_obstacles` | `obstacle_detector/Obstacles` | `obstacle_detector` 노드렛 (외부) | `daecar/rabacon_drive.py` |
| `/ar_pose_marker` | `ar_track_alvar_msgs/AlvarMarkers` | `ar_track_alvar` (외부) | `daecar/child_sign.py`, `limo_marker/6.marker_following_control.py`, `limo_marker/7-1.marker_combine_control.py`, `limo_marker/7-2.marker_combine_control.py` |
| `/usb_cam/image_rect_color/compressed` | `sensor_msgs/CompressedImage` | `usb_cam` + `image_proc` (외부) | `daecar/main_20.py`, `daecar/HSV.py`, `daecar/HSVtest.py` |
| `lidar_warning` | `std_msgs/String` (`safe` / `WARNING`) | `daecar/my_detect_obs.py` | `daecar/main_20.py` |
| `static_or_dynamic` | `std_msgs/String` | `daecar/my_detect_obs.py` | `daecar/main_20.py` |
| `light_obj` | `std_msgs/Float32` | `daecar/my_detect_obs.py` | `daecar/main_20.py` |
| `right_obj` | `std_msgs/Float32` | `daecar/my_detect_obs.py` | `daecar/main_20.py` (터널 조향값으로 사용) |
| `blocker_status` | `std_msgs/Int32` | `daecar/my_detect_obs.py` | `daecar/main_20.py` |
| `rotary_left` | `std_msgs/Int32` | `daecar/my_detect_obs.py` | `daecar/main_20.py` |
| `rotary_right` | `std_msgs/Int32` | `daecar/my_detect_obs.py` | `daecar/main_20.py` |
| `clear` | `std_msgs/String` | `daecar/my_detect_obs.py` | 없음 (`main_20.py` 쪽 구독이 주석 처리됨) |
| `object_condition` | `std_msgs/Float32` | `daecar/my_detect_obs.py` | 없음 (`main_20.py` 쪽 구독이 주석 처리됨) |
| `sign_id` | `std_msgs/Int32` | `daecar/child_sign.py` | `daecar/main_20.py` |
| `rabacon_drive` | `std_msgs/Float32` | `daecar/rabacon_drive.py` | `daecar/main_20.py` |
| `high_level/ackermann_cmd_mux/input/nav_0` | `ackermann_msgs/AckermannDriveStamped` | `daecar/main_20.py` | `racecar` 의 ackermann_cmd_mux (외부) |
| `/cmd_vel` | `geometry_msgs/Twist` | `limo_marker/6.marker_following_control.py`, `7-1.marker_combine_control.py`, `7-2.marker_combine_control.py` | 베이스 드라이버 (외부) |

`my_detect_obs 11.22 대구 최종.py` 는 `my_detect_obs.py` 와 같은 토픽을 발행하되 `rotary_left` / `rotary_right` 가 없습니다. launch 에서는 `my_detect_obs.py` 만 띄웁니다.

## Run

```bash
roslaunch daecar scale_total_launch.launch
```

`main_20.py` · `my_detect_obs.py` · `child_sign.py` · `rabacon_drive.py` 와
`racecar` 텔레옵, `obstacle_detector` 노드렛, `ar_track_alvar`, `image_proc` 를 함께 띄웁니다.

`scale_total_launch12.launch` 는 `main_20` 만 남긴 디버그용 축소판입니다.

## Vendored dependencies

벤더 ROS 패키지 10개는 이 저장소에 포함하지 않습니다 (`razor_imu_9dof` 의 GPLv3 포함).

```bash
wstool init src
wstool merge .rosinstall
wstool update
```

라이선스 현황은 `LICENSE-NOTES.md` 참조.
`.rosinstall` 항목 중 5개는 upstream 을 추정한 것이라 사용 전 확인이 필요합니다.

## Known quirks

**1. `src/CMakeLists.txt` 가 심볼릭 링크가 아닙니다.**
Windows 에서 `core.symlinks=false` 라 49바이트 텍스트 파일로 퇴화한 상태로 커밋됐습니다.
Linux 에서 클론한 뒤 복구하세요.

```bash
ln -sf /opt/ros/noetic/share/catkin/cmake/toplevel.cmake src/CMakeLists.txt
```

**2. `src/daecar/scripts/my_detect_obs 11.22 대구 최종.py`**
공백·한글·점이 섞인 파일명이지만 **의도적으로 유지**합니다 — 11월 22일 대구 최종 주행본이라는 출처 정보입니다.

**3. `package.xml` 의 maintainer 가 `wego@todo.todo` 입니다.**
교육용 키트의 `catkin_create_pkg` 템플릿 기본값이며 실제 주소가 아닙니다.
