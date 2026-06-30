# 한 부류(충돌/정적/동적)의 현재 활성 문제 스냅샷. 매 report 주기마다 latched로 발행.
# header.stamp = 하트비트(이 시각 기준 스냅샷). 갱신이 멈추면 모니터가 죽은 것.
std_msgs/Header header
TfProblem[]     problems       # 지금 이 순간 활성 문제 전부 (current_count == 길이)
uint32          current_count  # = problems 길이
uint32          total_count    # 런타임 누적(해제돼도 유지)
