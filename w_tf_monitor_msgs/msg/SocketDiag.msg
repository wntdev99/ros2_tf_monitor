# Zenoh 라우터 포트 관련 TCP 소켓 한 개의 진단 (요구 2·R7)
# 단위: *_bytes=바이트, rtt_ms=밀리초, retrans_total=개수
string  process              # 소유 프로세스 "name(pid)"
string  peer                 # 상대 주소:포트
bool    remote               # true=원격 머신, false=로컬(loopback)
uint16  code                 # OK / QUEUE_BACKLOG
int64   recv_q_bytes         # 커널 수신 큐 적체 (바이트)
int64   send_q_bytes         # 커널 송신 큐 적체 (바이트)
float64 rtt_ms               # 커널 tcp_info RTT (밀리초, -1 = 미상)
int64   retrans_total        # 누적 재전송 (개, -1 = 미상)
