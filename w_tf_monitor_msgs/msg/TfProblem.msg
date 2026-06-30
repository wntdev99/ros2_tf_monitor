# TF 문제 1건 (원소 타입). 토픽은 이 배열을 컨테이너(TfProblemSet)에 담아 스냅샷으로 발행.
# 단위: *_ms=밀리초, *_hz=Hz
uint8 TYPE_COLLISION      = 0
uint8 TYPE_STATIC_LOST    = 1
uint8 TYPE_STATIC_CHANGED = 2
uint8 TYPE_DYNAMIC_RATE   = 3
uint8 TYPE_DYNAMIC_DELAY  = 4
uint8 TYPE_STATIC_MISSING = 5

uint8 SEV_WARN  = 1
uint8 SEV_ERROR = 2

string  id                   # 안정적 키(예: edge 문자열) — 토픽 갱신·서비스 로그 상관용
uint8   type                 # TYPE_* 중 하나
uint8   severity             # SEV_*
string  edge                 # "parent->child"
string[] nodes               # 관련 노드 (충돌이면 경합 노드들)
builtin_interfaces/Time first_seen
builtin_interfaces/Time last_seen
bool    active               # 현재 활성 여부
uint32  occurrence_count     # 이 문제의 누적 발생 횟수
string  detail               # 사람이 읽는 한 줄

# ── 레이어 분해 (동적 문제에서 채움, 그 외 0) ──
float64 pub_pipeline_max_ms  # t1-t0  발행측 파이프라인 (실측, 머신간)
float64 transport_max_ms     # t2-t1  zenoh 전송 (실측)
float64 exec_max_ms          # t3-t2  ★모니터 executor pickup (실제 소비노드 아님)
float64 total_max_ms         # t3-t0  참고용 합
float64 measured_delay_ms    # 판정값 = pub+transport (nominal 대비)
float64 nominal_hz           # 학습된 평소 발행률 (맥락)
float64 nominal_delay_ms     # 학습된 평소 지연 (맥락)
