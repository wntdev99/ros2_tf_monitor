# 모니터링 대상 lookup 한 건의 진단 (요구 1·R6)
# 단위: compute_us=마이크로초, staleness_ms/expected_ms=밀리초
string  target
string  source
uint16  code                 # OK / LOOKUP_STALE / LOOKUP_BROKEN
float64 compute_us           # lookup 계산 시간(로컬 CPU)
float64 staleness_ms         # now - 데이터 시각 (-1 = 측정 불가/BROKEN)
float64 expected_ms          # 기대 staleness (0 = 미설정 → stale_warn 기준)
string  detail               # BROKEN 사유 등
