# ros2_tf_monitor

ROS 2 Jazzy + **rmw_zenoh** 환경에서 `/tf`·`/tf_static`의 발행률·다계층 지연·유실·
버퍼/전송 병목·TF 트리 예외·lookup SLA를 모니터링하는 진단 패키지 그룹.

설계 근거·검증 내역은 [`TECH_SPEC.md`](./TECH_SPEC.md) 참고.

## 패키지 구성

| 패키지 | 역할 |
|---|---|
| `w_tf_monitor` | 진단 노드(rclcpp) |
| `w_tf_monitor_msgs` | 진단 인터페이스(rosidl) — 숫자 필드 기반이라 PlotJuggler·rosbag에 적합 |

## 빌드

```bash
cd ~/ros2_ws
colcon build --packages-select w_tf_monitor_msgs w_tf_monitor
source install/setup.bash
```

## 실행

```bash
# 라우터와 동일 호스트(.202)에서 실행해야 소켓(R7) 진단이 유효
ros2 launch w_tf_monitor tf_monitor.launch.py
# 또는 파라미터 직접 지정
ros2 run w_tf_monitor tf_monitor_node --ros-args -p verbose:=true
```

## 발행 토픽

| 토픽 | 타입 | 내용 |
|---|---|---|
| `/tf_monitor/report` | `TfMonitorReport` | 매 주기 종합(summary + streams[] + lookups[] + sockets[]) — **녹화·plot 대상** |
| `/tf_monitor/summary` | `TfMonitorSummary` | 종합 상태(level + active_codes + 카운트) — **외부 한눈에 감시** |
| `/tf_monitor/events` | `TfAnomalyEvent` | spike 발생 시에만 — **사후 분석용** |
| `/diagnostics` | `DiagnosticArray` | rqt_robot_monitor 호환(스트림 OK/WARN + SUMMARY) |

## 주요 파라미터 (`config/tf_monitor.yaml`)

| 파라미터 | 기본 | 의미 |
|---|---|---|
| `verbose` | `false` | true면 매 주기 전체 텍스트 표 콘솔 출력. false면 토픽으로만, 콘솔은 문제 시 1줄(5s throttle) |
| `report_period_sec` | `2.0` | 리포트(구간) 주기 |
| `sample_rate` | `1` | 오버헤드 가드(N개당 1개 처리) |
| `window_size` | `512` | 퍼센타일/지터 롤링 윈도우 |
| `spike_warn_ms` | `50.0` | 레이어 지연 spike 임계(이상 이벤트 발행) |
| `rate_low_tol` | `0.2` | rate < expected*(1-tol)이면 `RATE_LOW` |
| `expected_rates` | `[]` | `"parent->child:hz"` 목록 — `RATE_LOW` 판정 |
| `lookups` | `[]` | `"target:source[:expected_ms]"` 목록 — lookup SLA(R6) |
| `transport_diag` | `true` | `ss` 기반 소켓 진단(R7) on/off |
| `queue_warn_bytes` | `4096` | Send-Q/Recv-Q 적체 경고 기준 |

## 단일 edge 정밀 측정: `tf_probe`

메인 노드는 모든 edge를 한 스레드에서 집계하므로 `executor_ms`(콜백 pickup)가 자기 부하에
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
기존 `tf_monitor_node`와 무관하게 단독 동작하며, `ss`/`popen`을 쓰지 않아 단일 스레드에서 블로킹이 없다.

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

## 에러 코드 (TfMonitorSummary.active_codes 비트마스크)

`RATE_LOW · TRANSPORT_SPIKE · PUB_SPIKE · EXEC_SPIKE · AUTHORITY_CONFLICT · MULTI_PARENT ·
CYCLE · NAN_OR_DENORM · FUTURE_STAMP · LOOKUP_STALE · LOOKUP_BROKEN · QUEUE_BACKLOG ·
MSG_LOSS · MULTI_ROOT`

`level`: 0=OK, 1=WARN, 2=ERROR(LOOKUP_BROKEN/CYCLE/NAN_OR_DENORM).

```bash
# 현재 상태 한눈에
ros2 topic echo --once /tf_monitor/summary
```

## rosbag 녹화 → 사후 분석 (요구 4: 안 보고 있어도 나중에 확인)

평상시 녹화만 돌려두면, 나중에 그 bag을 열어 "몇 시간 전 그 spike"를 정확히 재생할 수 있다.

### 녹화

```bash
# 진단 토픽만 녹화 (경량). /tf 원본까지 필요하면 /tf /tf_static 추가.
ros2 bag record -o tf_monitor_$(date +%Y%m%d_%H%M%S) \
  /tf_monitor/report /tf_monitor/summary /tf_monitor/events

# 장시간 녹화 시 용량 분할(예: ~1GB마다)
ros2 bag record --max-bag-size 1000000000 -o tf_diag \
  /tf_monitor/report /tf_monitor/summary /tf_monitor/events
```

> 녹화/재생 머신에도 `w_tf_monitor_msgs`가 설치·source 되어 있어야 한다(메시지 타입 필요).
> Zenoh는 타입 해시가 양단 일치해야 하므로, 다른 머신에서 볼 경우 그쪽도 빌드할 것.

### 사후 분석

```bash
# 1) 이상 이벤트만 빠르게 훑기 (언제·어디서·어느 레이어가 주범이었나)
ros2 bag play <bag> &
ros2 topic echo /tf_monitor/events

# 2) PlotJuggler로 시계열 replay
ros2 run plotjuggler plotjuggler
#   → File ▸ Open ROS2 bag ▸ <bag> 선택
#   → 플롯 예시 필드:
#      report/streams.<i>/iv_transport_max_ms   (구간 최대 전송지연 = spike)
#      report/streams.<i>/total_ms              (end-to-end 합 t3-t0)
#      report/streams.<i>/rate_hz, expected_hz
#      report/sockets.<i>/send_q_bytes, rtt_ms  (전송 레이어 병목)
#      events/transport_ms, executor_ms         (spike 순간 레이어 분해)
```

**plot 팁**: 누적 `*_ms`(mean)은 장기 추세, `iv_*_max_ms`(구간 최대)는 매 순간 spike를 본다.
스트림 배열 인덱스는 스트림 집합이 안정적이면 고정된다(가동 후 보통 안정). 순간 spike는
인덱스 변동과 무관한 `/tf_monitor/events`(self-contained·timestamped)로 보는 것이 가장 견고하다.
