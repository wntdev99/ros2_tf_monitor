# ros2_tf_monitor (jazzy)

ROS 2 Jazzy에서 `/tf`·`/tf_static`의 **TF 충돌 · 발행률 저하 · 지연 · 정적 관계 손실**을
감지·통지하는 진단 패키지 그룹. **RMW 무관** — 어떤 DDS(FastDDS·CycloneDDS 등)나 rmw_zenoh에서도
동작하도록 설계됐다(표준 `rmw_message_info`·그래프 API·tf2만 사용, 미들웨어 전용 코드 없음).

> 이 `jazzy` 브랜치는 RMW 종속(소켓/`ss` 기반) 노드를 제거하고 이식성 있는 노드만 남긴 버전이다.
> 설계 근거·검증 내역은 [`DESIGN_problem_topics.md`](./DESIGN_problem_topics.md) 참고.

## 패키지 구성

| 패키지 | 역할 |
|---|---|
| `w_tf_monitor` | 진단 노드(rclcpp): `tf_problem_monitor`(핵심) · `tf_probe`(단일 edge 정밀) + `tf_config_gen.py` |
| `w_tf_monitor_msgs` | 진단 인터페이스(rosidl) — 숫자 필드 기반이라 PlotJuggler·rosbag에 적합 |

## 빌드

```bash
cd ~/ros2_ws
colcon build --symlink-install --packages-select w_tf_monitor_msgs w_tf_monitor
source install/setup.bash
ros2 launch w_tf_monitor tf_problem_monitor.launch.py
```

## RMW 이식성 (any DDS / zenoh)

- **미들웨어 전용 코드 없음** — `rmw_message_info`(timestamp·seq·GID) + 그래프 API + tf2 표준만 사용.
- **QoS**: `/tf` 구독 reliability를 `tf_reliability`(reliable|best_effort)로 맞춘다. 발행자가
  best_effort면 구독도 best_effort여야 수신된다.
- **타임스탬프 미지원 RMW**: `source/received_timestamp`를 안 주는 RMW에서는 transport/delay 지표만
  자동 비활성(1회 안내 로그, `/diagnostics`의 `latency_available=false`). **rate·collision·static은 정상.**
- **GID 매칭**: static LOST(liveness)는 발행자 GID 매칭에 의존한다. 매칭이 확인된 RMW에서만 신뢰하고
  (`static_liveness_trusted`), 미검증 RMW에서는 자동으로 canTransform 폴백해 **오탐을 내지 않는다.**

## 단일 edge 정밀 측정: `tf_probe`

`tf_problem_monitor`는 모든 edge를 한 스레드에서 집계하므로 `executor_ms`(콜백 pickup)가 자기 부하에
흔들린다. **하나의 edge만 정밀하게** 보려면 격리 노드 `tf_probe`를 쓴다 — 구독이 `/tf` 하나뿐이고
콜백이 "대상 edge 필터 + 계산 + 발행"만 해 executor 경합이 최소다. **매 수신 메시지마다 1건**
(`/tf_probe/sample`, `TfProbeSample`) 발행한다.

```bash
ros2 run w_tf_monitor tf_probe --ros-args \
  -p parent_frame:=odom -p child_frame:=base_link \
  -p window:=100 -p decimate:=1
# 플로팅
ros2 run plotjuggler plotjuggler   # /tf_probe/sample 구독 → inst_hz / transport_ms / total_ms / rate_jitter_ms ...
```

| 파라미터 | 기본 | 의미 |
|---|---|---|
| `parent_frame` / `child_frame` | (필수) | 측정할 직접 edge |
| `window` | `100` | 롤링 평균/지터 표본 수 |
| `decimate` | `1` | N개당 1건만 발행(측정·카운트는 매 메시지). 초고주파 edge에서만 상향 |
| `include_static` | `true` | `/tf_static`도 구독 |

`TfProbeSample`: 순간값(`inst_hz`, `pub_pipeline_ms`/`transport_ms`/`executor_ms`/`total_ms`,
`inter_arrival_ms`, `seq`) + 롤링 추세(`rate_hz_avg`, `rate_jitter_ms`, `transport_avg_ms`,
`transport_max_ms`, `count`, `lost`). 단일 메시지 토픽이라 PlotJuggler에서 **배열 인덱스 문제 없이**
안정 스칼라 시계열로 바로 그려진다.

### 필드 단위 규약

메시지 필드 단위는 접미사로 표기한다: **`_ms`=밀리초, `_us`=마이크로초, `_hz`=Hz,
`_bps`=bits/sec, `_bytes`=바이트, `_pct`=%, `_sec`=초**. `count`/`lost`/`retrans_total`/
`num_*`는 개수. `bandwidth_bps`는 **bits/sec**(= 수신 TransformStamped 근사 바이트 × 8 / report 주기).

## TF 문제 감지/통지: `tf_problem_monitor`

운영 중 TF 문제를 **부류별 전용 토픽으로 현재 상태(스냅샷)** 통지하고, **과거 이력은 서비스**로
조회하는 독립 노드. 설계 근거는 [`DESIGN_problem_topics.md`](./DESIGN_problem_topics.md).
`ss`/`popen` 같은 OS·미들웨어 종속 호출을 쓰지 않아 단일 스레드에서 블로킹이 없고, 어떤 RMW에서도 동작한다.

```bash
ros2 launch w_tf_monitor tf_problem_monitor.launch.py
# 또는
ros2 run w_tf_monitor tf_problem_monitor --ros-args --params-file <config>.yaml
```

### 발행 토픽 / 서비스

| 토픽 | 타입 | 내용 |
|---|---|---|
| `~/tf_collision` | `TfProblemSet` | 같은 주기 내 동일 edge를 2+ 발행자가 냄(권한 충돌) |
| `~/static_tf` | `TfProblemSet` | static 관계 LOST / MISSING / CHANGED |
| `~/dynamic_tf` | `TfProblemSet` | 동적 tf 발행률 저하 / 지연 초과 |
| `~/get_problem_history` | `GetProblemHistory`(srv) | 해제분 포함 이력 조회(type/edge 필터) |
| `/diagnostics` | `DiagnosticArray` | 표준 헬스 스택 연동(rqt_robot_monitor·aggregator) — `diagnostics:=true`(기본) |

**스냅샷 의미론**: 각 토픽은 매 주기 **현재 활성 문제 전체**를 배열(`problems[]`)로 1건 발행(latched).
메시지 하나 = 완전한 현재 상태. `header.stamp`가 곧 **하트비트**(갱신 멈추면 모니터 사망).
`current_count`=활성 수, `total_count`=런타임 누적(해제돼도 유지). 해제된 문제 상세는 서비스로.

```bash
ros2 topic echo --once /tf_problem_monitor/dynamic_tf            # 현재 활성 문제
ros2 service call /tf_problem_monitor/get_problem_history \
  w_tf_monitor_msgs/srv/GetProblemHistory "{type_filter: 255, edge_filter: ''}"
```

### 문제 타입 (`TfProblem.type`)

| 값 | 타입 | 의미 |
|---|---|---|
| 0 | `COLLISION` | 같은 edge를 2+ GID/노드가 동시 발행 |
| 1 | `STATIC_LOST` | 공급되던 static의 **발행자가 그래프에서 전멸**(새 노드는 못 받음) |
| 2 | `STATIC_CHANGED` | 불변이어야 할 static 값이 런타임에 변경(이벤트성) |
| 3 | `DYNAMIC_RATE` | 발행률이 학습 nominal − `hz_margin` 미만 |
| 4 | `DYNAMIC_DELAY` | max delay가 학습 nominal + `delay_margin_ms` 초과 |
| 5 | `STATIC_MISSING` | config 지정했으나 한 번도 공급/조회 안 됨(오설정·노드 미기동) |

### 평상시 텔레메트리 (`debug:=true`) — plot/튜닝용

문제일 때만 알리는 것과 별개로, **평소 얼마나 임계에 가까운지**를 plot하려면 `debug:=true`.
매 주기 `~/telemetry`(`TfTelemetry`)로 현재값·학습 nominal·**headroom**(임계까지 여유)을 발행한다.
기본 off라 운영엔 부하 0이며, 측정은 이미 하던 것을 노출만 한다(단일 스레드 유지).

```bash
ros2 run w_tf_monitor tf_problem_monitor --ros-args -p debug:=true \
  -p "telemetry_edges:=['odom->base_footprint','map->odom']"
```

- **고정 슬롯**: `telemetry_edges` 순서대로 `streams[i]`가 **불변**으로 매핑된다 → 런타임에 다른
  edge가 생기고 죽어도 인덱스가 안 밀리고, PlotJuggler에서 보던 series가 끊기지 않는다.
  (비우면 all-mode: 발견 순서로 슬롯 예약. 안정성·탐색 편의상 **명시 권장**.)
- 설정한 edge가 미발행이면 그 슬롯은 `present=false`, `current_hz=0`으로 남아 **죽음이 한눈에**.
- **headroom**: `hz_headroom`, `delay_headroom_ms`가 0으로 수렴 → "곧 터진다". 음수면 그 항목 트립.
- **index-안정 요약 스칼라**: `min_hz_headroom`, `min_delay_headroom_ms`, `worst_edge`(hz/delay를
  마진 대비 정규화해 통합 비교한 진짜 최악 edge), `num_streams`. 한 줄만 띄워 전체 헬스 추적.

```bash
# PlotJuggler 예
#   telemetry/min_delay_headroom_ms                 (전체 헬스 한 줄, index-안정)
#   telemetry/streams.0/current_delay_ms, nominal_delay_ms   (슬롯0 추세 vs 기준)
#   telemetry/streams.0/delay_headroom_ms                    (슬롯0 여유)
```

### 일시적 tf 처리 — `dynamic_tf.tracked_edges`

런타임에 BT가 잠깐 만들었다 없애는 tf(도킹 시 도크 위치 등)는, 그냥 두면 발행이 끝나는 순간
`current_hz=0`이 되어 **DYNAMIC_RATE 오탐**으로 남는다(정상 종료인데 문제로 기록됨).
이를 막으려면 **추적할 상시 tf만 `tracked_edges`에 명시**한다.

```yaml
dynamic_tf:
  tracked_edges: ["odom->base_link", "map->odom"]   # 이것만 RATE/DELAY/부재 추적
```
- 지정 시: **목록의 edge만** 동적 판정. 일시적 tf는 *언제 생기든* 무시되어 이슈로 안 남는다.
- 비우면: 전체 동적 tf 추적(하위호환, 개발용). **운영 배포는 명시 권장**(결정적·재시작에 견고).
- **충돌 감지는 목록과 무관하게 전역** — 예기치 않은 발행자가 끼어드는 것 자체가 문제이므로.
- **추적 edge가 완전히 끊기면 지속 알람**: `count=0`이면 마진과 무관하게 항상 `DYNAMIC_RATE`
  ("발행 중단")를 내고, **만료(`stream_expiry_sec`) 예외**라 죽은 채로도 알람이 사라지지 않는다.
  ("안 들어온다고 안 쏘는 게 아니라" — 상시 tf 사망을 놓치지 않음.) 비추적 edge만 만료 대상.

### config 후보 자동 생성: `tf_config_gen.py`

`tracked_edges`·`relations`·`telemetry_edges`를 손으로 다 적기 번거로우면, 현재 떠 있는 tf를
잠깐 관측해 **config 형식 그대로 출력**하는 일회성 유틸을 쓴다. 출력을 복붙해 필요한 것만 남기면 된다.

```bash
# 실제 tf를 보려면 그 환경의 미들웨어/도메인에서 실행할 것
ros2 run w_tf_monitor tf_config_gen.py --ros-args -p duration_sec:=5.0
ros2 run w_tf_monitor tf_config_gen.py 2>/dev/null > tf_edges.yaml   # 로그 빼고 저장
```
동적/정적 edge를 분류해 `dynamic_tf.tracked_edges`(관측 hz 주석 포함)·`static_tf.relations`·
`telemetry_edges` 블록으로 출력하고 종료한다. hz는 관측창 기반 근사치(주석)다.

### 표준 헬스 스택 연동 (`/diagnostics`)

리치 토픽(TfProblemSet·telemetry)과 별개로, 표준 `diagnostic_msgs/DiagnosticArray`를 `/diagnostics`에
매 주기 발행한다(`diagnostics:=true` 기본). rqt_robot_monitor·diagnostic_aggregator·상위 감독 노드가
그대로 소비한다. 상태 이름은 **고정**(aggregator/rqt 트리 안정):

- `tf_monitor: Collision` / `: Static` / `: Dynamic` — 카테고리 롤업(최악 레벨 + 활성/누적 수)
- `tf_monitor: <edge>` — **tracked_edges 마다 고정 행**. OK면 "50.0 Hz", 문제면 사유(예: "발행 중단").
  critical tf 완전 중단은 **ERROR**, 단순 rate 저하/지연은 WARN.
- `tf_monitor: Self` — 하트비트. 갱신이 끊기면 aggregator가 **STALE** 부여 → 모니터 사망 감지.

```bash
# aggregator + rqt 로 "TF" 그룹 보기 (analyzer config 동봉)
ros2 run diagnostic_aggregator aggregator_node --ros-args \
  --params-file $(ros2 pkg prefix w_tf_monitor)/share/w_tf_monitor/config/tf_diagnostics_analyzers.yaml
ros2 run rqt_robot_monitor rqt_robot_monitor
```

### 판정 모델 — 학습 nominal로부터의 절대 편차

기동 후 `baseline.warmup_sec`(기본 10초)는 **판정 보류 + nominal 학습**(시스템 안정화 겸용).
이후 nominal 고정. 동적 판정은 각 edge가 **자기 평소값에서 절대 마진만큼 벗어남**으로 한다
(전역 마진 하나로 모든 동적 tf 커버, edge별 설정 불필요).
- `delay = t2 − t0 = pub_pipeline + transport`(transport 포함, exec 제외).
- 문제 시 pub/transport/exec **max**를 첨부해 병목 위치를 표시.

### 운영 노트 (꼭 읽을 것)

- **`delay_margin_ms`는 환경별 튜닝 필요**. 바쁜 머신은 스케줄링 지터로 기본 20ms가 빡빡해
  거짓 `DYNAMIC_DELAY`가 누적될 수 있다. 실측 nominal·지터를 보고 상향한다.
- **`exec_ms`는 모니터 자신의 콜백 pickup**이지 실제 소비 노드의 exec가 아니다. 판정에서 제외,
  진단용으로만 첨부. 값이 크면 "모니터 과부하 → 측정 타이밍 자체를 의심"하라는 신호.
- **모니터는 자기 자신에게 도달하는 delay를 잰다.** transport는 *발행자 → 모니터* 구간이므로,
  특정 머신의 소비 지연을 정확히 보려면 **그 tf를 쓰는 머신에 모니터를 둔다(머신당 1개 권장).**
- **STATIC_LOST 감지 지연**은 미들웨어 참가자 생존 타임아웃에 의존한다. 노드 **정상 종료**는
  ~1초, **하드 크래시(`kill -9`)** 는 DDS/Zenoh lease 만료까지(수~십 초) 지연. `static_tf.debounce_count`로
  디스커버리 지연·재시작 공백의 거짓 LOST를 흡수.
- **clock offset**: 판정은 nominal 대비 편차라 오프셋이 상쇄돼 보정 불요. 표시 transport만
  `min(t2−t1)`로 자동 보정. 근본 해결은 머신 간 chrony/PTP 시간동기.

> 주요 파라미터는 [`config/tf_problem_monitor.yaml`](./w_tf_monitor/config/tf_problem_monitor.yaml) 참고.

## rosbag 녹화 → 사후 분석

평상시 진단 토픽만 녹화해 두면, 나중에 bag을 열어 "그때 무엇이 문제였는지"를 재생할 수 있다.

```bash
# 진단 토픽 녹화 (경량). /tf 원본까지 필요하면 /tf /tf_static 추가.
ros2 bag record -o tf_diag_$(date +%Y%m%d_%H%M%S) \
  /tf_problem_monitor/tf_collision /tf_problem_monitor/static_tf \
  /tf_problem_monitor/dynamic_tf /tf_problem_monitor/telemetry /diagnostics

# 사후 분석: 이력 서비스는 런타임 전용이므로, 지난 문제는 위 토픽 replay로 확인
ros2 bag play <bag> &
ros2 topic echo /tf_problem_monitor/dynamic_tf     # 활성 문제 스냅샷
ros2 run plotjuggler plotjuggler                    # telemetry/streams.0/delay_headroom_ms 등
```

> 녹화/재생 머신에도 `w_tf_monitor_msgs`가 설치·source 되어 있어야 한다(메시지 타입 필요).
> 다른 머신에서 볼 경우 타입 해시 일치를 위해 그쪽도 빌드할 것.

**plot 팁**: `telemetry`의 고정 슬롯(`streams.<i>`)은 `telemetry_edges` 순서로 불변이라 인덱스가
안 흔들린다. 전체 헬스는 index-안정 스칼라 `telemetry/min_delay_headroom_ms` 한 줄로 본다.
