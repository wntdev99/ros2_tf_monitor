# tf_monitor 종합 상태 — 외부에서 "정상/문제"를 한눈에 (요구 3)
# 에러 코드 정의: 아래 상수는 본 패키지의 모든 'code' / active_codes 비트에서 공통 사용.

# 비트마스크용 코드 (active_codes). 개별 항목의 uint16 code 필드도 같은 의미 사용.
uint32 OK=0
uint32 RATE_LOW=1               # 0x0001 발행 hz가 기대치 미만
uint32 TRANSPORT_SPIKE=2        # 0x0002 전송(t2-t1) 튐
uint32 PUB_SPIKE=4              # 0x0004 발행 파이프라인(t1-t0) 튐
uint32 EXEC_SPIKE=8            # 0x0008 executor(t3-t2) 튐
uint32 AUTHORITY_CONFLICT=16   # 0x0010 동일 child를 복수 publisher가 발행
uint32 MULTI_PARENT=32         # 0x0020 한 child에 부모 2개 이상
uint32 CYCLE=64               # 0x0040 트리에 사이클
uint32 NAN_OR_DENORM=128      # 0x0080 NaN/Inf 또는 비정규화 쿼터니언
uint32 FUTURE_STAMP=256       # 0x0100 header.stamp 미래
uint32 LOOKUP_STALE=512       # 0x0200 lookup staleness 초과
uint32 LOOKUP_BROKEN=1024     # 0x0400 lookup 변환 불가
uint32 QUEUE_BACKLOG=2048     # 0x0800 소켓 Send-Q/Recv-Q 적체
uint32 MSG_LOSS=4096          # 0x1000 시퀀스 유실
uint32 MULTI_ROOT=8192        # 0x2000 트리 분리(루트 2개 이상)

# diagnostic level 호환 (0 OK / 1 WARN / 2 ERROR)
uint8 LEVEL_OK=0
uint8 LEVEL_WARN=1
uint8 LEVEL_ERROR=2

builtin_interfaces/Time stamp
uint8    level
uint32   active_codes          # 위 코드들의 OR 비트마스크
string[] active_code_names     # 사람용 코드 이름 목록
uint32   num_streams
uint32   num_conflicts
uint32   num_broken_lookups
uint32   num_anomalies_total   # 시작 이후 누적 이상 이벤트 수
string   summary               # 한 줄 요약
