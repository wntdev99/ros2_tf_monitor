# 한 스트림(publisher GID × edge)의 진단. code 값은 TfMonitorSummary의 코드와 동일 의미.
string  edge                 # "parent->child"
string  publisher_node
string  gid                  # 단축 hex
bool    is_static
uint16  code                 # 이 스트림 대표 코드 (0=OK)

# 발행률 (요구 1)
float64 rate_hz
float64 expected_hz          # 0 이면 미설정
float64 rate_jitter_ms

# 레이어별 지연 평균 (누적)
float64 pub_pipeline_ms      # t1 - t0
float64 transport_ms         # t2 - t1
float64 executor_ms          # t3 - t2
float64 total_ms             # t3 - t0 (end-to-end 합, 요구 1)

# 구간(직전 report 이후) 최대 — spike 추적 (요구 2)
float64 iv_pub_max_ms
float64 iv_transport_max_ms
float64 iv_exec_max_ms
float64 iv_total_max_ms

# 분포/품질
float64 transport_p95_ms
float64 clock_offset_ms      # = transport min (시계 오프셋 추정)
uint64  count
uint64  lost
float64 loss_pct
float64 bandwidth_bps        # 대역폭 (요구 2)
