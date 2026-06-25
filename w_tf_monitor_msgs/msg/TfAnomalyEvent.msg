# 이상 발생 순간을 한 레코드로 묶은 이벤트 — 사후 분석/한순간 spike 추적 (요구 2·4)
# 임계 초과 시에만 /tf_monitor/events 로 산발 발행. rosbag으로 영속화 가능.
# 단위: *_ms=밀리초, *_bytes=바이트, rtt_ms=밀리초, retrans_total=개수, bandwidth_bps=bits/sec
builtin_interfaces/Time stamp
string  edge
string  publisher_node
uint16  code                 # 주범 분류(TRANSPORT_SPIKE/PUB_SPIKE/EXEC_SPIKE/...)
string  dominant_layer       # "pub" | "transport" | "executor"

# 그 순간의 레이어 분해 (요구 2: t1/t2/t3 어디서 얼마나)
float64 total_ms
float64 pub_pipeline_ms
float64 transport_ms
float64 executor_ms
float64 expected_total_ms

# 그 순간의 전송 레이어 컨텍스트 (병목 레이어 전부)
int64   send_q_bytes
int64   recv_q_bytes
float64 rtt_ms
int64   retrans_total
float64 bandwidth_bps
