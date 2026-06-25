# tf_monitor — 기술 스펙 (TECH_SPEC)

> ROS 2 Jazzy + **rmw_zenoh_cpp** 환경에서 `/tf`·`/tf_static`의 발행 속도, 다계층 지연,
> 버퍼/전송 병목, TF 트리 예외, lookup SLA 위반을 모니터링하는 진단 패키지.

- **상태**: Phase 1~4 구현·로컬 검증 완료(2026-06-25). 실 환경(`.202`) 통합 검증 대기
- **작성일**: 2026-06-25
- **대상 배포판**: ROS 2 Jazzy
- **RMW**: `rmw_zenoh_cpp` (이 패키지는 Zenoh 전용 메커니즘에 의존함)
- **구현 언어**: C++ (rclcpp)
- **토폴로지 가정**: 다중 머신, **시계 동기됨(PTP/NTP)** — 단 잔여 오프셋 보정 로직 포함
- **배포/실행 호스트**: 이 패키지는 **`192.168.34.202`에서 실행**된다. 같은 호스트에서 **rmw_zenohd 라우터가
  기본 config로 상주**(LISTEN `*:7447`). 즉 모니터와 라우터가 **동일 호스트** → admin space·소켓을 loopback으로 직접 관측 가능.
- **실측 토폴로지(2026-06-25)**:
  - `.202` 로컬 노드들(robot_state_publisher, can_bus_monitor×3, phidget_load_ce, python3, w_robot_testbench 등) → **loopback TCP** `127.0.0.1:7447`로 라우터 연결.
  - **`.201`은 별도 머신** → LAN TCP `192.168.34.201 → 192.168.34.202:7447`로 라우터 연결.
  - 로컬/원격 판별은 소켓 peer IP로 자명(127.0.0.1=로컬, 192.168.34.201=원격).
  - 벤더 zenoh = `zenoh-cpp-vendor 0.2.9`(libzenohc), 별도 apt `zenohd 1.9.0` 존재. **SHM 비활성, TCP 전송.**
- **실측 /tf QoS**: RELIABLE, KEEP_LAST(depth 100), VOLATILE.
- **이중 robot_state_publisher는 의도된 설계**: 두 머신 각각 독립 ros2_control(하나는 **로봇팔**, 하나는 **스워브 드라이브**)을
  구동하며, 각 ros2_control이 자기 `robot_description`을 로드 → 각각 별도 RSP가 **서로 겹치지 않는 TF 서브트리**를 `/tf`에 발행.
  GID `3e.95…`/`7f.2b…`. **노드명 중복은 정상**이며, 충돌 판정은 edge(child frame) 단위로만 해야 함(아래 R5).
  한 RSP는 `.202` 로컬, 다른 하나는 `.201` 원격 → edge별 출신 머신/전송경로가 다름.

---

## 0. 전제 — DDS가 아니라 Zenoh

이 환경의 RMW는 `rmw_zenoh_cpp`이다. 따라서 통상적인 DDS 기반 TF 진단 기법
(Fast DDS Statistics Module, RTPS 히스토리 캐시 introspection 등)은 **적용 불가**하며,
Zenoh 고유 메커니즘을 사용한다.

### 확인된 사실 (근거 기반)

| 항목 | 확인 내용 | 근거 |
|---|---|---|
| 기본 전송 | **TCP only** (`tcp/localhost:0`, 라우터 `tcp/localhost:7447`), UDP 멀티캐스트 디스커버리 비활성, **SHM 미사용**(Jazzy 기본) | rmw_zenoh design.md (jazzy) |
| 메시지 attachment | 매 메시지: **8B seq(int64 LE) + 8B source_timestamp(ns int64 LE) + 1B gid_len + 16B publisher GID** | rmw_zenoh design.md (jazzy) |
| MessageInfo | `source_timestamp`, `received_timestamp`, `publisher_gid`, `publication_sequence_number` 제공 | rmw_message_info_s |
| 그래프 디스커버리 | liveliness token `@ros2_lv/<domain>/<session>/<node>/<entity>/...` | rmw_zenoh design.md |
| 혼잡 제어 | RELIABLE+KEEP_ALL → **BLOCK**(백프레셔), KEEP_LAST → DROP 경향. TRANSIENT_LOCAL depth = publication cache 크기 | rmw_zenoh design.md |
| admin space | **활성**(`enabled: true`, read 권한) → 세션/링크 locator(IP)·liveliness 토큰 쿼리 가능 | DEFAULT_RMW_ZENOH_ROUTER_CONFIG.json5:793 (실측) |
| 트래픽 stats | ❌ **미컴파일** — 벤더 libzenohc(0.2.9)에 stats 심볼 전무, router config에 stats 키 없음 | 실측 (strings/grep) |

참고 링크:
- https://github.com/ros2/rmw_zenoh/blob/jazzy/docs/design.md
- https://docs.ros.org/en/jazzy/Installation/RMW-Implementations/Non-DDS-Implementations/Working-with-Zenoh.html
- https://zenoh.io/blog/2025-10-20-zenoh-imoogi/

---

## 1. 핵심 설계: 4-타임스탬프 지연 분해 모델

외부 모니터 노드는 **타 프로세스의 Zenoh TX/RX 버퍼를 직접 읽을 수 없다**(핵심 제약).
대신 각 메시지의 4개 시각을 비교하여 레이어별 지연을 분해한다.

각 `TransformStamped` 단위로:

- **t0 = `header.stamp`** — 원본 노드의 데이터 생성 시점
- **t1 = `source_timestamp`** — publisher가 Zenoh put 호출한 시점 (attachment)
- **t2 = `received_timestamp`** — 로컬 rmw/Zenoh 세션 수신 시점
- **t3 = 콜백 내 `now()`** — executor가 콜백에 전달한 시점

| 구간 | 계산 | 의미 |
|---|---|---|
| 발행 파이프라인 | t1 − t0 | publisher 측 처리/직렬화/스케줄링 ("버퍼에 늦게 들어감") |
| 전송(wire) | t2 − t1 | 네트워크/Zenoh 라우팅/TCP ("통신이 느림") |
| 수신 전달(executor) | t3 − t2 | 구독 큐엔 쌓였으나 executor가 못 꺼냄 (콜백 starvation) |

**시퀀스 갭 결합**으로 버퍼 구분 완성:
- seq 미도착(갭) → 유실 (publisher DROP 혼잡 or 네트워크 손실) = "버퍼에 안 쌓임"
- seq 도착 + (t2−t1) 큼 → 전송 지연 = "통신이 느림"
- seq 정상 + (t3−t2) 큼 → 수신측 executor/콜백 병목 = "버퍼에서 못 가져옴"

**시계 오프셋 처리**: t1은 publisher 시계, t2/t3는 로컬 시계. 다중 머신이므로 PTP/NTP 동기
전제이나, GID(=머신/세션)별 `min(t2−t1)` 롤링 추적을 오프셋 추정치로 사용해 잔여 편차를 보정한다.

---

## 2. 요구사항 → 기능 매핑 및 가능성 판정

| # | 원 요구사항 | 판정 | 구현 메커니즘 |
|---|---|---|---|
| R1 | 노드별 /tf 발행속도(평균/지터 등) | ✅ | GID→노드명 매핑, inter-arrival 기반 순간 Hz + p50/p95/p99 + 지터(σ) |
| R2 | 노드별 subscribe 지연 | ✅ | 4-타임스탬프 t2−t1 |
| R3a | publisher 버퍼 상태 | ⚠️ 프록시(강화) | seq 갭 + 혼잡모드(RELIABLE+KEEP_LAST→BLOCK) + **노드→라우터 소켓의 커널 Send-Q/Recv-Q**(라우터 로컬이라 직접 관측) |
| R3b | subscriber 버퍼 상태 | ⚠️ 프록시(강화) | t3−t2(executor 지연) + QoS depth 대비 백로그 + **라우터→구독자 소켓 Send-Q**(라우터가 못 밀어내면 구독자 정체) |
| R4 | tf_static 스냅샷 + 신규 | ✅ | TRANSIENT_LOCAL+RELIABLE 구독 → latched + 신규 수신, 변경 감지 |
| R5 | 겹침/충돌/끊김/예외 감지 | ✅ | 그래프 구성: **edge(child frame) 단위 authority 충돌**(노드명 동일은 정상, 같은 child를 2개 GID가 발행할 때만 충돌), 다중 부모, 사이클, 고아 subtree, NaN/비정규화 쿼터니언, 미래시각/만료. 서브트리별 출신 머신(로컬/원격) 귀속으로 .201 링크 지연→해당 서브트리 stale 격리 |
| R6a | lookup 예상치 대비 이상 | ✅ | 자체 tf2 buffer lookup 측정 + 체인 SLA 합성 |
| R6b | static 변환이 느린 원인 | ✅ | lookup 계산시간 vs 데이터 staleness 분리 + t3−t2 |
| R7a | TCP 통신 건전성 | ✅(OS) | Zenoh 세션 소켓을 `/proc/net/tcp`·`ss -ti`로 추적 → retrans/RTT/큐 |
| R7b | 대역폭/로컬·원격/레이어 병목 | ✅ | 라우터가 **로컬**이라 모든 노드↔라우터 소켓 + 라우터↔`.201` LAN 링크를 한 호스트에서 관측. 대역폭=수신 메시지 직접계산, 로컬/원격=peer IP, 병목=소켓 Send-Q/Recv-Q + RTT/retrans. **stats feature 불필요**해짐 |

**불가/정정:**
- 타 프로세스 Zenoh 버퍼 직접 바이트 관찰 → 불가(프록시만).
- "TCP" 가정은 본 환경에선 정확(Zenoh 기본 TCP). DDS였다면 통상 UDP라 오해였을 것.

---

## 3. 추가 기능 (티어 분류)

요구 성립 여부 기준으로 분류. T0=필수(1차), T1=권장(1차 후반), T2=선택(2차).

| 기능 | 티어 | 근거 |
|---|---|---|
| 시퀀스 기반 유실 감지 | **T0** | 버퍼/통신 구분의 필수 축 |
| 퍼센타일/히스토그램/지터(Welford) | **T0** | "지터/최대지연" 요구의 정확 구현 |
| 시계 오프셋 추정/보정 | **T0** | 다중 머신 — 잔여 오프셋 안전망 |
| 이상 임계치 SLA 설정(YAML) | **T0** | lookup 이상 판정의 입력 |
| 모니터 오버헤드 가드(샘플링/디시메이션) | **T0** | 고주파 /tf 관찰 교란 방지 |
| DiagnosticArray 출력 | **T1** | rqt_robot_monitor 연동 |
| TF 그래프 헬스 시각화(DOT/온라인) | **T1** | 운영 편의 |
| Prometheus/CSV exporter | **T2** | 외부 대시보드 |

---

## 4. 모듈 아키텍처

**패키지 그룹** (repo `ros2_tf_monitor`): 컨테이너 디렉터리 아래 두 패키지
- `w_tf_monitor` — 진단 노드(rclcpp)
- `w_tf_monitor_msgs` — 진단 인터페이스(rosidl): `TfMonitorReport/Summary/StreamDiag/LookupDiag/SocketDiag/AnomalyEvent`.
  숫자 필드 기반 → PlotJuggler 시계열·rosbag 영속화 적합. 에러코드 상수는 `TfMonitorSummary`에 정의.

```
w_tf_monitor (rclcpp)
├── core/         /tf·/tf_static 구독(올바른 QoS), 4-타임스탬프 수집,
│                 GID↔노드 매핑(liveliness), 발행률/지연 통계, seq 유실
├── graph/        TF 트리 구성 + 예외 감지(충돌/사이클/끊김/NaN/만료)
├── lookup/       자체 tf2 buffer lookup 측정 + 체인 SLA 합성 판정
├── transport/    노드↔라우터 + 라우터↔원격 소켓 진단(/proc/net/tcp, ss -ti):
│                 링크별 Send-Q/Recv-Q·RTT·retrans, 로컬/원격 peer IP 분류,
│                 + admin space(로컬 loopback 쿼리)로 세션/링크 토폴로지 메타데이터
└── report/       자체 진단 토픽 + DiagnosticArray + 임계치 알람 + (옵션) exporter
```

### 통계 엔진
- 온라인 평균/분산: Welford 알고리즘
- 퍼센타일: 롤링 윈도우(설정 가능) 기반 p50/p95/p99
- 지터: inter-arrival 표준편차

### 인터페이스 (구현됨)
- 입력: `/tf`(RELIABLE/KEEP_LAST(100)/VOLATILE), `/tf_static`(TRANSIENT_LOCAL+RELIABLE)
- 출력 토픽:
  - `/tf_monitor/report` (`w_tf_monitor_msgs/TfMonitorReport`) — 주기 종합(summary+streams[]+lookups[]+sockets[]), 녹화·plot용
  - `/tf_monitor/summary` (`TfMonitorSummary`) — level+active_codes 비트마스크+카운트, 외부 한눈에
  - `/tf_monitor/events` (`TfAnomalyEvent`) — spike 시 산발, 사후 분석용
  - `/diagnostics` (`DiagnosticArray`) — rqt_robot_monitor 호환(스트림 OK/WARN + SUMMARY)
- 파라미터: `verbose`, `report_period_sec`, `sample_rate`, `window_size`, `spike_warn_ms`,
  `rate_low_tol`, `expected_rates`, `lookups`, `transport_diag`, `queue_warn_bytes` 등 (README 참고)
- 콘솔: 기본(`verbose:false`)은 토픽으로만 진단, 콘솔은 문제 시 1줄(5s throttle). `verbose:true`면 전체 표.

---

## 5. 제약·리스크 (검증 필요 항목 포함)

1. **Zenoh `stats` feature 빌드 여부** — ✅ **검증 완료(2026-06-25): 미컴파일**. 따라서 Zenoh
   링크 트래픽 통계는 불가, transport 진단은 **OS 소켓 레벨 + 수신 메시지 직접 측정**으로 확정.
   admin space는 활성이므로 로컬/원격 판별·토폴로지 메타데이터엔 사용.
2. **시계 동기 잔여 오프셋** — 동기됐다 가정하나 보정 로직 필수.
3. **타 프로세스 버퍼 직접 관찰 불가** — 프록시 추정임을 보고서에 명시.
4. **OS 소켓 inspection 권한** — Send-Q/Recv-Q 등 큐 수치는 `/proc/net/tcp`로 누구나 읽으나,
   **소켓→프로세스(노드) 매핑**(ss의 `users:`)은 동일 사용자 또는 권한 필요. 모니터를 로봇 노드와
   동일 사용자로 실행하면 해결. 컨테이너 분리 시 `/proc`·net namespace 공유 확인.
5. **모니터 오버헤드** — 고주파 /tf에서 자기 교란 방지(T0 가드).

---

## 6. 구현 단계(Phase)

- **Phase 1 (Core + T0)**: ✅ **구현·검증 완료(2026-06-25)**. 구독/QoS, 4-타임스탬프, GID↔노드,
  발행률/지연분해/지터/유실, 오버헤드 가드(sample_rate). 로컬 격리 라우터 + 모사 publisher(arm/swerve)로
  end-to-end 검증: 50/30Hz 정확 검출, GID→노드명 복원, transport≈0.2ms, R5 오탐 없음.
  (SLA YAML 기반 lookup 이상판정은 Phase 2로 이관 — Phase 1은 측정/수집까지)
  - **검증 중 발견·수정**: `/tf_static`의 transient_local **latched 백로그**(구독 전 발행분)는 `t2−t1`이
    수 초로 찍혀 전송지연 통계를 오염시킴 → `source_timestamp < node_start`면 transport/pub 통계에서 제외(count/edge 등록은 유지).
  - **실 환경 피드백 반영 보강(2026-06-25)**: 집계 단위를 edge → **스트림(GID×edge)** 으로 전환하여
    같은 edge를 복수 publisher가 낼 때 rate/jitter가 섞이지 않도록 분리. 레이어별(pub/transport/exec)
    **지터(stddev)·p95** 출력. **시계오프셋 = transport min** 으로 추정(stddev는 오프셋 불변이라 실제 지터 그대로),
    원격 publisher의 음수 transport(예 −42ms)에서 상수 오프셋과 실제 변동(~1ms)을 분리. static rate 산출 제외.
    충돌(R5)은 별도 `[conflicts]` 섹션에 당사자(노드명+GID+오프셋·로컬/원격 추정) 명시.
  - **장기 모니터링 보강**: 누적 통계(평생 평균, 추세용)는 spike가 묻히므로, DiagnosticArray에
    **구간(interval) 지표**(`iv_rate_hz`, `iv_transport_max_ms`, `iv_*_jitter` 등)를 추가. 매 report마다 리셋되어
    "그 구간만의" 값을 내보냄 → PlotJuggler/rqt_plot으로 매 순간 spike 추적 가능. 누적+구간 동시 제공.
- **Phase 2 (Graph + Lookup)**: ✅ **구현·검증 완료(2026-06-25)**.
  - tf2 `BufferCore`에 수신 transform 직접 적재(유효한 것만).
  - **그래프 예외(R5)**: 다중 루트(forest/끊김), 다중 부모(트리 위반), 사이클(DFS back-edge),
    값 유효성(NaN/Inf, 비정규화 쿼터니언, 미래시각) — `streams_` 기반이라 tf2 내부 선택과 독립.
  - **lookup SLA(R6)**: 파라미터 `lookups`("target:source[:expected_ms]")로 지정. 매 report마다
    lookup 수행 → **계산시간(compute, 로컬 CPU)** 과 **staleness(now−데이터시각)** 를 분리 측정,
    expected 초과 시 STALE, 변환 불가 시 BROKEN(tf2 사유 포함). 텍스트+DiagnosticArray 양쪽 출력.
  - 검증: map→odom→base_link→camera(static) 체인에서 compute(us)/staleness 분리 확인,
    다중 부모(base_link←odom,world)·다중 루트 감지, 존재하지 않는 frame BROKEN 처리 확인.
- **Phase 3 (Transport)**: ✅ **구현·검증 완료(2026-06-25)**.
  - `ss -tinpH state established`로 라우터 포트(:7447) 관련 소켓 조회·파싱(State 컬럼 생략 자동 감지).
  - 소켓별 **Send-Q/Recv-Q(커널 큐=버퍼 신호)·RTT·retrans·소유 프로세스(노드)·로컬/원격(peer IP)** 추출.
  - 큐가 `queue_warn_bytes` 초과 시 적체 경고. 텍스트+DiagnosticArray(`recv_q_bytes`,`send_q_bytes`,`rtt_ms`,`retrans_total`) 출력.
  - 라우터가 `.202` 로컬이라 stats feature 없이도 노드↔라우터·라우터↔`.201` 링크를 한 호스트에서 관측.
  - 검증: 로컬 rmw_zenohd에 연결된 8개 소켓에서 프로세스명/loopback=로컬/RecvQ·SendQ/RTT 정상 추출.
  - (Zenoh admin space 토폴로지 쿼리는 후속 — 현재 소켓 레벨로 R7 핵심 충족)
- **Phase 4 (Report/판정/영속화)**: ✅ **구현·검증 완료(2026-06-25)**.
  - 인터페이스 패키지 `w_tf_monitor_msgs` 도입(패키지 그룹화). 숫자 필드 메시지 3종 발행.
  - **에러코드 판정**: 스트림/lookup/소켓/그래프의 모든 예외를 `active_codes` 비트마스크 + `SUMMARY`(level/카운트)로 환원.
  - **이상 이벤트**: spike 시 `TfAnomalyEvent`로 {주범 레이어 + 3분해 + 소켓 큐/RTT/retrans + 대역폭}을 한 레코드로.
  - **신규 측정**: `total_ms`(t3−t0 end-to-end, ms), `bandwidth_bps`(bits/sec), `expected_hz` 대비 `RATE_LOW`.
  - **단위 규약**: 메시지 필드는 접미사로 단위 표기(`_ms`/`_us`/`_hz`/`_bps`=bits·sec/`_bytes`/`_pct`), 각 .msg에 범례 주석.
  - **영속화**: 숫자 필드라 `ros2 bag record /tf_monitor/*` → PlotJuggler replay로 사후 분석(운영 절차는 README).
  - 검증: `/tf_monitor/summary` 와이어 수신(AUTHORITY_CONFLICT/level), 이상 이벤트가 34ms total을 executor 레이어로 정확 귀속.
  - 남음(T2, 선택): TF 그래프 DOT 시각화, Prometheus/CSV exporter, Zenoh admin space 토폴로지.

### 디버깅 요구(운영 관점) 대응

| 요구 | 대응 |
|---|---|
| 1. 오래 켜두고 정해진 hz/지연 추종 | `rate_hz vs expected_hz`(RATE_LOW), 레이어별 mean + `total_ms`(합) |
| 2. 순간 spike·어느 레이어·관련 병목 전부 | `iv_*_max`(구간 최대) + `TfAnomalyEvent`(주범+3분해+소켓 큐/RTT/retrans+대역폭) |
| 3. error_code로 한눈에 | `active_codes` 비트마스크 + `TfMonitorSummary`(level/names/counts) |
| 4. 안 보고 있어도 나중에 | 숫자 필드 메시지 → rosbag 녹화 → PlotJuggler replay (README 가이드) |

---

## 7. 미해결/검증 대기 항목

- [x] rmw_zenoh 번들 zenohd의 `stats` feature 활성 여부 확인 → **미컴파일 확정**(2026-06-25)
- [x] Zenoh admin space 활성 여부 → **활성 확정**(read 권한). 라우터가 `.202` 로컬이므로 loopback 쿼리 → 권한/네트워크 이슈 없음
- [x] /tf 실제 QoS → RELIABLE/KEEP_LAST(100)/VOLATILE 확정. publisher 2개(robot_state_publisher, GID 상이)
- [x] rclcpp MessageInfo `source_timestamp`/`received_timestamp`/`publisher_gid`/seq 접근 → 구현·검증 완료
- [x] 소켓 진단 권한 → 로컬 동일 사용자 실행 시 `ss -tinpH`로 프로세스/큐/RTT 정상 추출(검증). 컨테이너 분리 시 `/proc`·netns 공유 확인 필요
- [x] 두 robot_state_publisher → **정상 설계 확정**: 머신별 독립 ros2_control(로봇팔 / 스워브 드라이브)이
      각자 robot_description 로드 → 겹치지 않는 서브트리 발행. 충돌 판정은 edge 단위로 한정
- [ ] **실 환경(`.202`) 통합 검증**: 실제 로봇 트래픽으로 R1~R7 + 요구 1~4 동작 + 다른 머신에서 plot 시 msgs 설치/타입해시 일치 확인
- [ ] **운영 점검**: 실측에서 드러난 두 RSP의 전체 frame 중복 발행(auth=2) 원인, `.201` 시계 오프셋(~42ms) 동기 상태
