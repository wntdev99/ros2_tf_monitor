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
