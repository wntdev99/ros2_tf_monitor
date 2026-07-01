# 설계 확정본 — TF 문제 감지/통지 (collision · static · dynamic)

> 브랜치: `rmw_zenohd-devel` (기존 `rmw_zenohd` 코드와 분리 작업)
> 상태: **설계 확정 / 구현 전**. diagnostics 연동은 전 기능 설계·검증 완료 후 **최후에** 구현.
> 본 문서는 구현 착수 전 합의된 스펙의 박제본이다.

---

## 0. 목적과 범위

ROS 2 Jazzy + **rmw_zenoh** 환경에서 `/tf`·`/tf_static`을 모니터링하여 세 부류의 문제를
감지하고, 각 부류를 **전용 토픽으로 현재 상태(스냅샷)** 통지하며, **과거 이력은 서비스**로
조회한다. 기존 `w_tf_monitor`(report/summary 계열)와 충돌하지 않는 **신규 토픽/메시지/서비스**로
추가한다.

세 부류:
1. **충돌(COLLISION)** — 같은 edge를 둘 이상의 노드/GID가 동시에 발행.
2. **정적(STATIC)** — config 지정 관계만 검사. 조회되던 static이 끊김 / 불변값이 변경됨.
3. **동적(DYNAMIC)** — 발행 중인 모든 동적 tf. 발행률 저하 / 지연 초과.

---

## 1. 핵심 원칙

### 1.1 상태 토픽 = 배열 스냅샷 (개별 이벤트 ❌)
문제를 **한 건씩** publish하면 산발적 이벤트 스트림이 되어, 소비자가 "지금 활성 문제 전부"를
재조립해야 한다. 그래서 **`TfProblem`은 원소 타입**이고, 토픽은 그 배열을 담은 **컨테이너 스냅샷**을
나른다.

- 매 report 주기마다 **활성 문제 전체**를 담은 메시지 1건 발행 (사용자 결정: 매 주기 = 하트비트 겸용).
- **latched(transient_local)**: 새 구독자도 즉시 현재 전체 스냅샷 수신.
- `header.stamp`가 곧 하트비트 — 갱신이 멈추면 모니터가 죽은 것.

### 1.2 현재 상태(토픽) vs 과거 이력(서비스)
- **토픽** = 항상 흐르는 *현재 게이지*(가볍게). 해제된 문제는 다음 스냅샷에서 빠진다.
- **서비스** = 필요할 때만 *과거 로그* 조회. 해제분 포함, **링버퍼 상한**.
- `total_count`(누적)는 문제가 해제돼도 유지된다. `current_count`만 줄어든다.

### 1.3 디바운스(떨림 방지)
표본 1건이 나쁘다고 즉시 active로 올리면 토픽이 깜빡인다(플래핑). **연속 N회 위반 시 active,
연속 N회 정상 시 해제**(`debounce_count`). 경계에서의 진동을 흡수한다.

---

## 2. 측정 정의 (4-타임스탬프)

| 기호 | 의미 | 시계 |
|---|---|---|
| t0 | `header.stamp` (데이터 생성) | 발행 머신 |
| t1 | `source_timestamp` (zenoh put) | 발행 머신 |
| t2 | `received_timestamp` (로컬 수신) | 수신 머신 |
| t3 | 콜백 `now()` (executor pickup) | 수신 머신 |

레이어 분해:
```
pub_pipeline = t1 - t0      (발행측 파이프라인, 머신간)
transport    = t2 - t1      (zenoh 전송)
exec         = t3 - t2      (★모니터 executor pickup — 2.3 참조)
```

### 2.1 동적 판정에 쓰는 delay = pub + transport
```
delay = t2 - t0 = pub_pipeline + transport
```
**transport는 이미 포함된다.** exec만 의도적으로 제외한다(2.3). "노드에 실제로 도달하기까지"의
지연이 곧 이 값이다.

### 2.2 발행률(hz)
수신(t2) **inter-arrival** 기준 → exec(t3-t2)가 자동 제외된다. 오프셋 불변(같은 수신 시계끼리의 차).

### 2.3 exec는 "모니터 자신의" pickup — 판정 제외, 진단 첨부
`exec = t3 - t2`는 **모니터의 executor가 콜백을 집어든 시각**으로 잰 값이다. 실제 그 tf를 쓰는
소비 노드의 exec 지연과 **무관**하다. 따라서:
- **판정에서 제외**(모니터가 바빠도 tf에 죄를 씌우지 않음).
- **진단용으로는 첨부**: `exec_max`가 크면 "모니터 과부하 → 이 순간 측정 타이밍 자체를 의심하라"는
  신호. 메시지 주석에 그렇게 라벨한다.

### 2.4 한계: 모니터는 "자기 자신에게 도달하는" delay를 잰다
transport는 *발행자 → 모니터* 구간이다. 모니터가 .202에 있고 소비 노드가 .201이면 그쪽 transport는
다르다. **회피 불가한 물리적 사실.**
→ 운영 원칙: **delay를 정확히 보려면 그 tf를 실제로 쓰는 머신에 모니터를 둔다(머신당 1개 권장).**

---

## 3. 판정 모델 — "학습 nominal로부터의 절대 편차"

`hz`·`delay` 임계는 **절대 % 가 아니라, 학습한 평소값(nominal)에서 절대 마진만큼 벗어남**으로
판정한다.

```
DYNAMIC_RATE  : current_hz    <  nominal_hz    - hz_margin        (예: nominal 50 - 10 = 40 미만)
DYNAMIC_DELAY : current_delay >  nominal_delay + delay_margin_ms  (예: nominal 5 + 20 = 25ms 초과)
```

**이 모델을 고른 이유:**
- nominal을 edge별로 자동 학습하므로 **"모든 동적 tf"를 일일이 설정할 필요가 없다.** 전역 마진 하나면 끝.
- 마진이 절대값이라 **예측 가능**하고, 작은 nominal에서 %가 떨리던 문제가 없다.

### 3.1 워밍업 / nominal 고정
- **`warmup_sec`(기본 10초)**: 기동 직후 이 구간은 **판정 보류 + nominal 학습**. 다른 노드들의
  안정화 시간도 겸한다.
- **`freeze_after_warmup: true`**: 학습한 nominal을 **고정**. 서서히 악화되는 열화를 잡기 위함
  (갱신형은 기준이 같이 끌려가 "개구리 삶기"가 됨). 재학습은 서비스/파라미터로 수동 트리거.

### 3.2 clock offset — 판정엔 자동 상쇄, 표시만 자동 보정
- 판정이 "nominal 대비 편차"이므로 현재·nominal **둘 다 같은 오프셋을 담고 있어 빼는 순간 상쇄**된다.
  → **판정에 오프셋 보정 불필요.**
- 보정은 **사람이 읽는 절대 ms 표시**용으로만: 윈도우 내 **`min(t2 - t1)`** 을 오프셋 추정치로 자동
  산출해 뺀다(음수 transport 방지). 고정 숫자가 아니라 자동.
- NTP/PTP 재동기로 오프셋이 급변하면 nominal 무효 → `min(t2-t1)` 급변 감지 시 자동 re-baseline.
- 근본 해결: .201/.202 간 chrony/PTP 시간동기(별도 운영 항목).

---

## 4. 메시지 / 서비스 인터페이스 (신규, `w_tf_monitor_msgs`)

### 4.1 원소 타입 `TfProblem.msg`
```
# 단위: *_ms=밀리초, *_hz=Hz
uint8 TYPE_COLLISION    = 0
uint8 TYPE_STATIC_LOST  = 1
uint8 TYPE_STATIC_CHANGED = 2
uint8 TYPE_DYNAMIC_RATE  = 3
uint8 TYPE_DYNAMIC_DELAY = 4
uint8 TYPE_STATIC_MISSING = 5

uint8 SEV_WARN  = 1
uint8 SEV_ERROR = 2

string  id                   # 안정적 키 (예: edge 문자열) — 토픽 갱신·서비스 로그 상관용
uint8   type
uint8   severity
string  edge                 # "parent->child"
string[] nodes               # 관련 노드 (충돌이면 경합 노드들)
builtin_interfaces/Time first_seen
builtin_interfaces/Time last_seen
bool    active
uint32  occurrence_count     # 이 문제의 누적 발생 횟수
string  detail               # 사람이 읽는 한 줄

# ── 레이어 분해 (동적 문제에서 채움, 그 외 0) ──
float64 pub_pipeline_max_ms  # t1-t0  발행측 파이프라인 (실측, 머신간)
float64 transport_max_ms     # t2-t1  zenoh 전송 (실측)
float64 exec_max_ms          # t3-t2  ★모니터 executor pickup (실제 소비노드 아님)
float64 total_max_ms         # t3-t0  참고용 합
float64 measured_delay_ms    # 판정에 쓴 값 = pub+transport, nominal 대비
float64 nominal_hz           # 학습된 평소 발행률 (맥락)
float64 nominal_delay_ms     # 학습된 평소 지연 (맥락)
```

### 4.2 컨테이너(스냅샷) — 3개 토픽 공통 골격 `TfProblemSet.msg`
```
std_msgs/Header header       # stamp = 하트비트(이 시각 기준 스냅샷)
TfProblem[]     problems     # 지금 이 순간 활성 문제 전부
uint32          current_count # = problems.size()
uint32          total_count   # 런타임 누적 (해제돼도 유지)
```

### 4.3 토픽 3종 (모두 `TfProblemSet`, latched, 매 주기 스냅샷)
| 토픽 | 담는 type |
|---|---|
| `/tf_monitor/tf_collision` | TYPE_COLLISION |
| `/tf_monitor/static_tf`    | TYPE_STATIC_LOST / TYPE_STATIC_CHANGED / TYPE_STATIC_MISSING |
| `/tf_monitor/dynamic_tf`   | TYPE_DYNAMIC_RATE / TYPE_DYNAMIC_DELAY |

### 4.4 이력 서비스 (통합 1개) `GetProblemHistory.srv`
```
# request
uint8   type_filter   # 255 = 전체
string  edge_filter   # "" = 전체
---
# response
TfProblem[] history   # 해제분 포함 (링버퍼 상한 내)
uint32  total_count
uint32  dropped_count # 상한 초과로 버려진 오래된 건수
```

---

## 5. 기능별 판정 규칙

### 5.1 충돌 (COLLISION)
- 같은 edge(`parent->child`)를 **2개 이상의 서로 다른 GID/노드**가 발행하면 충돌.
- "동시에"의 정의: **같은 report 주기 내 둘 다 활성**(별도 윈도우 없이 주기로 단순화). 필요 시
  `collision_window_ms`로 세분화 가능.
- `nodes[]` = 경합 노드 목록. `occurrence_count` = 누적 발생.
- 해제 시 active=false로 스냅샷에서 제외, `total_count` 유지, 서비스 이력에 남김.

### 5.2 정적 (STATIC) — 공급자 생존(liveness) 기반
- **config `relations`에 지정한 관계만** 검사.
- **공급자 추적**: `/tf_static` 수신 시 `edge → 발행 GID`를 기록. 매 주기
  `get_publishers_info_by_topic("/tf_static")`로 살아있는 발행자 GID 집합을 얻어 비교.
- `STATIC_LOST`(liveness): 한 번 공급됐던 관계인데 **공급자 GID가 그래프에서 전멸** →
  새로 뜨는 노드는 이 static을 받을 수 없음. (tf2 버퍼는 static을 영구 보존하므로
  `canTransform`만으로는 LOST를 절대 못 잡는다 — 그래서 liveness로 판정.)
  - 다홉(체인) 관계처럼 직접 공급자가 없는 경우만 `canTransform` 폴백으로 LOST 판정.
- `STATIC_MISSING`: config에 지정했으나 **한 번도 공급/조회된 적 없음**(워밍업 경과 후) →
  오설정 또는 발행 노드 미기동. (LOST는 "있다 사라짐", MISSING은 "처음부터 없음".)
- `STATIC_CHANGED`(`detect_value_change: true`): 불변이어야 할 static 값이 런타임에 바뀜
  (노드 재시작 등으로 다른 값 재발행) → 조용한 변경 감지(이벤트성, 1주기 후 자동 해제).
- 같은 static을 둘이 다른 값으로 발행 = 충돌과 겹침(type만 COLLISION으로 분류).

> **LOST 감지 지연 특성(중요)**: liveness는 미들웨어의 참가자 생존 타임아웃에 의존한다.
> 노드가 **정상 종료**하면 undiscovery가 빨라 ~1초 내 LOST. **하드 크래시(`kill -9`)** 는
> 종료 통보가 없어 DDS/Zenoh lease가 만료될 때까지(수~십 초) 그래프에 남아 LOST가 늦다.
> `static_tf.debounce_count`(기본 2)로 디스커버리 지연·재시작 공백의 거짓 LOST를 흡수한다.

### 5.3 동적 (DYNAMIC)
- 대상 범위: `dynamic_tf.tracked_edges` 지정 시 **그 edge만**, 비우면 전체 동적 tf(하위호환).
  - 이유: BT가 런타임에 생성/종료하는 **일시적 tf**(도킹 도크 위치 등)는 발행이 끝나면 `cur_hz=0`이
    되어 RATE 오탐·history 오염을 일으킨다. "안정화 시 발견 집합 고정"은 *재시작 타이밍*에 취약
    (이미 도킹 중이면 도크 tf가 박제됨)하므로, **config 명시(결정적)** 를 택했다. 운영 배포 권장.
  - **충돌 감지는 tracked_edges와 무관하게 전역** — 예기치 않은 발행자 끼어듦 자체가 문제.
- 워밍업 후 각 edge nominal_hz / nominal_delay 고정.
- `DYNAMIC_RATE` / `DYNAMIC_DELAY` 판정은 3장 모델.
- 문제 레코드에 pub/transport/exec **max** 첨부(병목 위치 식별).

- **추적 대상 발행 중단 = 지속 알람**: `tracked_edges`에 명시된 edge가 완전히 끊기면(count=0),
  마진 비교와 무관하게 항상 `DYNAMIC_RATE`("발행 중단")를 낸다. 저율 tf(nominal < hz_margin)가
  0Hz여도 마진 비교만으론 안 걸리는 허점을 막고, "안 들어오면 그게 문제"를 보장한다.

### 5.4 프레임 churn 만료
발행이 끊긴 프레임이 목록에 영구 잔류하면 메모리가 는다. `stream_expiry_sec` 이상 미수신 스트림은
만료(삭제)한다. **단 `tracked_edges`에 명시된 edge는 만료 예외** — 죽어도 스트림을 유지해 알람을
지속한다(위 "발행 중단" 지속). 비추적/all-mode 스트림만 churn 방지를 위해 만료.

### 5.5 평상시 텔레메트리 (`debug`) — plot/튜닝
문제 스냅샷은 이진적(문제/침묵)이라 "임계에 얼마나 가까운지"가 안 보인다. `debug:=true`면 매 주기
`~/telemetry`(`TfTelemetry`)로 현재값·학습 nominal·**headroom**을 발행한다(기본 off, 측정은 기존 것을
재사용 → 단일 스레드 유지, 추가 측정 없음).
- **고정 슬롯 배열**: `telemetry_edges`(config) 순서대로 `streams[i]`가 불변 매핑 → 런타임 추가/삭제·
  재실행에도 인덱스가 안 흔들려 PlotJuggler series가 끊기지 않는다. 미발행 edge는 `present=false`로
  슬롯 유지(죽음 가시화). 비우면 all-mode(발견 순서 슬롯 예약).
  - 설계 근거: edge별 개별 토픽(토픽 폭증)·배열 인덱스 불안정 둘 다 회피. "이름 대신 고정 위치"로 해결.
- **headroom**: `hz_headroom = cur_hz − (nominal_hz − hz_margin)`,
  `delay_headroom_ms = (nominal_delay + delay_margin) − cur_delay`. 0 수렴 = 임박, 음수 = 트립.
- **index-안정 요약 스칼라**: `min_hz_headroom`, `min_delay_headroom_ms`, `worst_edge`(hz/delay를
  마진 대비 정규화해 통합 비교한 최악 edge), `num_streams`.

---

## 6. config 신설 키 (초안)
```yaml
collision:
  enable: true
  debounce_count: 3
static_tf:
  relations: ["map->odom"]        # 검사할 static 관계 (이것만)
  detect_value_change: true
  debounce_count: 2               # LOST/MISSING 디바운스(CHANGED는 이벤트성이라 즉시)
dynamic_tf:
  hz_margin: 10.0                 # nominal hz 에서 이만큼↓ → DYNAMIC_RATE
  delay_margin_ms: 20.0           # nominal delay 에서 이만큼↑ → DYNAMIC_DELAY
  debounce_count: 3
  tracked_edges: ["odom->base_link", "map->odom"]  # 추적 한정(비우면 전체). 일시 tf 오탐 방지
  overrides: []                   # 특정 edge만 다른 마진(선택)
baseline:
  warmup_sec: 10.0
  freeze_after_warmup: true
debug: false                       # true면 ~/telemetry 발행(plot/튜닝)
telemetry_edges: ["odom->base_footprint", "map->odom"]  # 고정 슬롯 순서(비우면 all-mode)
clock:
  offset_correction: true         # 표시 전용(판정엔 상쇄로 불요)
history:
  capacity: 256                   # 서비스 이력 링버퍼 상한
debug: false                       # ~/telemetry 발행(plot/튜닝)
diagnostics: true                  # /diagnostics 발행(표준 헬스 스택)
diagnostics_hardware_id: ""
```

---

## 6.5 diagnostics 연동 (구현 완료)
리치 토픽과 별개로 `diagnostic_msgs/DiagnosticArray`를 `/diagnostics`에 매 주기 발행(`report()` 안에서
직접 구성, 추가 의존성 없음, 매 주기 발행이 곧 하트비트). 상태 이름 고정으로 aggregator/rqt 트리 안정:
- `tf_monitor: Collision/Static/Dynamic` — 카테고리 롤업(최악 레벨 + 활성/누적 수)
- `tf_monitor: <edge>` — tracked_edges 마다 고정 행(OK시 hz, 문제시 사유). 완전 중단=ERROR, 저하=WARN.
- `tf_monitor: Self` — 하트비트(끊기면 aggregator STALE = 모니터 사망 감지).
- 레벨 매핑: SEV_WARN→WARN(1), SEV_ERROR→ERROR(2), 갱신 끊김→STALE(3, aggregator).
- analyzer config: `config/tf_diagnostics_analyzers.yaml`(startswith "tf_monitor", timeout 5s).

---

## 7. 미해결/후속
- 리소스(기존 `tf_monitor_node` 한정): `popen(ss)` 블로킹 제거 등. (본 노드는 ss 미사용·리소스 반영 완료)
- 안전 반응용 경량 워치독(50–100ms) — 별도 논의(diagnostics Self + STALE로 1차 생존감지는 확보).
- 실환경(.201/.202) 통합 검증 + 시간동기(chrony/PTP).
