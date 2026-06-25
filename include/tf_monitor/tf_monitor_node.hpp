// Copyright 2026
// tf_monitor - Phase 1 (Core + T0)
//
// /tf, /tf_static 를 구독해 메시지별 4-타임스탬프를 수집하고
// publisher(GID)·edge(parent->child) 단위로 발행률/지터/지연 분해/유실을
// 집계하는 코어 노드. (TECH_SPEC §1, §2 R1·R2·R4 / §3 T0)

#ifndef TF_MONITOR__TF_MONITOR_NODE_HPP_
#define TF_MONITOR__TF_MONITOR_NODE_HPP_

#include <array>
#include <cstdint>
#include <map>
#include <string>
#include <unordered_map>
#include <unordered_set>

#include "rclcpp/rclcpp.hpp"
#include "rmw/types.h"
#include "tf2_msgs/msg/tf_message.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"

#include "tf_monitor/running_stat.hpp"

namespace tf_monitor
{

/// 한 publisher(GID) 단위 집계. 유실 감지는 시퀀스 번호가 publisher별로
/// 단조 증가한다는 점을 이용한다. (TECH_SPEC §1 시퀀스 갭)
struct PublisherStat
{
  std::string node_name {"(unknown)"};   // GID->node 매핑 결과
  std::string gid_hex;
  uint64_t last_seq {0};
  bool has_seq {false};
  uint64_t received {0};                 // 수신한 메시지(TFMessage) 수
  uint64_t lost {0};                      // 시퀀스 갭으로 추정한 유실 수
  std::unordered_set<std::string> edges;  // 이 publisher가 내보내는 edge 집합
  // 전체 transport. min()이 곧 시계오프셋 추정치, stddev()는 오프셋에 불변인 실제 지터.
  RunningStat transport_ms;               // t2 - t1
};

/// 한 "스트림"(publisher GID × edge) 단위 집계.
/// 같은 edge를 여러 GID가 발행해도(auth>1) 스트림별로 분리 측정하므로
/// rate/jitter가 섞이지 않는다. (per-(GID,edge) 분리)
struct StreamStat
{
  std::string gid;                        // publisher GID(hex)
  std::string edge;                       // "parent->child"
  bool is_static {false};
  uint64_t count {0};
  int64_t last_arrival_ns {0};            // 직전 수신 시각(t2)
  RunningStat interarrival_ms;            // 수신 간격(rate/jitter) — static은 미집계
  RunningStat transport_ms;               // t2 - t1  (mean/stddev=지터/min=오프셋/p95)
  RunningStat pub_pipeline_ms;            // t1 - t0
  RunningStat executor_ms;                // t3 - t2
  // 구간(interval) 누적기: 매 report마다 reset → plot으로 매 순간 spike 추적용
  IntervalAcc iv_interarrival;
  IntervalAcc iv_transport;
  IntervalAcc iv_pub_pipeline;
  IntervalAcc iv_executor;
};

class TfMonitorNode : public rclcpp::Node
{
public:
  explicit TfMonitorNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void on_tf(const tf2_msgs::msg::TFMessage & msg, const rclcpp::MessageInfo & info, bool is_static);
  void refresh_gid_map();
  void report();

  static std::string gid_to_hex(const rmw_gid_t & gid);
  static std::string gid_to_hex(const std::array<uint8_t, RMW_GID_STORAGE_SIZE> & gid);

  // 구독
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr sub_tf_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr sub_tf_static_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr pub_diag_;
  rclcpp::TimerBase::SharedPtr report_timer_;
  rclcpp::TimerBase::SharedPtr gid_timer_;

  // t2/t3를 rmw 타임스탬프와 같은 시스템 클럭으로 측정 (sim time 무관)
  rclcpp::Clock system_clock_ {RCL_SYSTEM_TIME};
  // 노드 구독 시작 시각(ns, system). 이 시각 이전에 발행된 메시지는
  // transient_local latched 백로그이므로 전송지연 통계에서 제외한다. (static 검증에서 발견)
  int64_t node_start_ns_ {0};

  // 집계 저장소
  std::unordered_map<std::string, PublisherStat> pubs_;   // key: gid_hex
  std::map<std::string, StreamStat> streams_;             // key: "gid|parent->child"
  std::unordered_map<std::string, std::string> gid_node_; // gid_hex -> node name

  // 파라미터
  std::string tf_topic_;
  std::string tf_static_topic_;
  int qos_depth_ {100};
  double report_period_sec_ {2.0};
  std::size_t window_size_ {512};
  int sample_rate_ {1};        // N개당 1개만 처리 (오버헤드 가드)
  uint64_t msg_counter_ {0};
};

}  // namespace tf_monitor

#endif  // TF_MONITOR__TF_MONITOR_NODE_HPP_
