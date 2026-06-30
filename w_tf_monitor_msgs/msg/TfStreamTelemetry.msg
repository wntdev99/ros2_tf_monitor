# 한 edge의 평상시 텔레메트리(원소). TfTelemetry.streams[] 의 고정 슬롯에 들어감.
# 단위: *_ms=밀리초, *_hz=Hz
string  edge                 # "parent->child" (슬롯 식별 확인용)
string  publisher_node
bool    present              # 이번 주기에 수신됨(false면 슬롯만 존재 = 미발행/죽음)
bool    learned              # nominal 학습 완료(false면 워밍업 중, headroom 무의미)
# ── 현재값(이번 주기) ──
float64 current_hz
float64 current_delay_ms     # = pub+transport 의 주기 max
float64 pub_pipeline_max_ms
float64 transport_max_ms
float64 exec_max_ms          # 모니터 executor 기준(실제 소비노드 아님)
# ── 학습 기준 ──
float64 nominal_hz
float64 nominal_delay_ms
# ── headroom: 임계까지 여유 (음수면 그 항목은 문제 상태) ──
float64 hz_headroom          # current_hz - (nominal_hz - hz_margin)
float64 delay_headroom_ms    # (nominal_delay + delay_margin) - current_delay
uint32  count                # 이번 주기 수신 수
