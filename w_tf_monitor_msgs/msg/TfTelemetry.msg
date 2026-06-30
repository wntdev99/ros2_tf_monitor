# 평상시 텔레메트리 스냅샷 (debug=true 일 때만 ~/telemetry 로 발행).
# streams 는 config telemetry_edges 순서(또는 all-mode 슬롯 예약)로 고정 → 인덱스가 흔들리지 않음.
std_msgs/Header        header              # stamp = 하트비트
TfStreamTelemetry[]    streams             # 고정 슬롯 배열 (streams[i] = 정해진 edge로 불변)
# ── index에 흔들리지 않는 요약 스칼라 (한눈 헬스) ──
float64 min_hz_headroom                    # 전체 중 가장 위태로운 hz 여유
float64 min_delay_headroom_ms              # 전체 중 가장 위태로운 delay 여유
string  worst_edge                         # min_delay_headroom_ms 를 만든 edge
uint32  num_streams                        # 이번 주기 발행 중(present)인 스트림 수
