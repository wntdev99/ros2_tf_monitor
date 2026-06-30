# 단일 edge 정밀 측정 — 매 수신 메시지마다 1건 발행(raw).
# tf_probe 노드 전용. 격리 노드라 executor 경합 없이 순수 측정.
# 단위: *_ms=밀리초, *_hz=Hz
builtin_interfaces/Time stamp   # 이 메시지의 transform header.stamp (= t0, 데이터 생성 시각)
string  edge                    # "parent->child"
string  publisher_node          # GID→노드명(미해결 시 "(unknown)")
string  gid                     # publisher GID 단축 hex
uint64  seq                     # publication sequence number (유실 점검용)
bool    static_tf               # /tf_static 출처 여부
bool    latched                 # 구독 전 발행분(transient_local backlog) — 지연값 신뢰 불가

# ── 순간값 (이 메시지 한 건) ──
float64 inter_arrival_ms        # 직전 수신과의 간격(t2 기준), 첫 표본은 0
float64 inst_hz                 # 1000/inter_arrival_ms (0이면 미정)
float64 pub_pipeline_ms         # t1 - t0 (발행 파이프라인)
float64 transport_ms            # t2 - t1 (전송)
float64 executor_ms             # t3 - t2 (이 노드의 콜백 pickup)
float64 total_ms                # t3 - t0 (end-to-end)

# ── 롤링 윈도우(최근 window개) 단기 추세 ──
float64 rate_hz_avg             # 평균 발행률
float64 rate_jitter_ms          # inter-arrival 표준편차
float64 transport_avg_ms        # 전송 평균
float64 transport_max_ms        # 전송 최대(윈도우 내)
uint64  count                   # 누적 수신 수
uint64  lost                    # 누적 유실 추정(시퀀스 갭)
