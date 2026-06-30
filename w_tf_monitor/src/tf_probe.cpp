// Copyright 2026
// tf_probe — 단일 edge 정밀 측정 노드.
//
// 메인 모니터(w_tf_monitor)는 /tf의 모든 edge를 한 노드/단일 스레드에서 집계하므로
// report·소켓진단·다수 콜백이 executor를 점유해 t3(콜백 pickup) 측정이 자기교란된다.
// tf_probe는 구독이 /tf(+/tf_static) 하나뿐이고 콜백이 "대상 edge 필터 + 계산 + 발행"만
// 하므로 executor 경합이 최소이며, 매 수신 메시지마다 raw 표본을 발행한다(per-message).

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <iomanip>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <unordered_map>

#include "rclcpp/rclcpp.hpp"
#include "rmw/types.h"
#include "tf2_msgs/msg/tf_message.hpp"
#include "w_tf_monitor_msgs/msg/tf_probe_sample.hpp"

namespace tf_monitor
{

namespace
{
constexpr int64_t kInvalidSeq = -1;

std::string gid_hex(const rmw_gid_t & gid)
{
  static const char * h = "0123456789abcdef";
  std::string s(2 * RMW_GID_STORAGE_SIZE, '0');
  for (size_t i = 0; i < RMW_GID_STORAGE_SIZE; ++i) {
    s[2 * i] = h[(gid.data[i] >> 4) & 0xF];
    s[2 * i + 1] = h[gid.data[i] & 0xF];
  }
  return s;
}
}  // namespace

class TfProbe : public rclcpp::Node
{
public:
  TfProbe()
  : rclcpp::Node("tf_probe")
  {
    parent_ = declare_parameter<std::string>("parent_frame", "");
    child_ = declare_parameter<std::string>("child_frame", "");
    tf_topic_ = declare_parameter<std::string>("tf_topic", "/tf");
    tf_static_topic_ = declare_parameter<std::string>("tf_static_topic", "/tf_static");
    const int depth = declare_parameter<int>("qos_depth", 100);
    window_ = static_cast<size_t>(declare_parameter<int>("window", 100));
    decimate_ = declare_parameter<int>("decimate", 1);
    if (decimate_ < 1) {decimate_ = 1;}
    const bool include_static = declare_parameter<bool>("include_static", true);

    if (parent_.empty() || child_.empty()) {
      RCLCPP_FATAL(get_logger(), "parent_frame/child_frame 파라미터가 필요합니다.");
      throw std::runtime_error("parent_frame/child_frame required");
    }
    edge_ = parent_ + "->" + child_;

    auto tf_qos = rclcpp::QoS(rclcpp::KeepLast(static_cast<size_t>(depth)))
      .reliable().durability_volatile();
    auto static_qos = rclcpp::QoS(rclcpp::KeepLast(static_cast<size_t>(depth)))
      .reliable().transient_local();

    sub_tf_ = create_subscription<tf2_msgs::msg::TFMessage>(
      tf_topic_, tf_qos,
      [this](const tf2_msgs::msg::TFMessage & m, const rclcpp::MessageInfo & i) {
        this->on_tf(m, i, false);
      });
    if (include_static) {
      sub_static_ = create_subscription<tf2_msgs::msg::TFMessage>(
        tf_static_topic_, static_qos,
        [this](const tf2_msgs::msg::TFMessage & m, const rclcpp::MessageInfo & i) {
          this->on_tf(m, i, true);
        });
    }
    pub_ = create_publisher<w_tf_monitor_msgs::msg::TfProbeSample>("/tf_probe/sample", 200);

    using namespace std::chrono_literals;
    gid_timer_ = create_wall_timer(1s, [this]() {this->refresh_gid();});

    node_start_ns_ = clock_.now().nanoseconds();
    RCLCPP_INFO(
      get_logger(), "tf_probe 시작: edge=%s tf=%s window=%zu decimate=%d",
      edge_.c_str(), tf_topic_.c_str(), window_, decimate_);
  }

private:
  void refresh_gid()
  {
    for (const auto & ep : get_publishers_info_by_topic(tf_topic_)) {
      const auto & g = ep.endpoint_gid();
      std::string s(2 * g.size(), '0');
      static const char * h = "0123456789abcdef";
      for (size_t i = 0; i < g.size(); ++i) {
        s[2 * i] = h[(g[i] >> 4) & 0xF]; s[2 * i + 1] = h[g[i] & 0xF];
      }
      gid_node_[s] = (ep.node_namespace() == "/")
        ? ep.node_name() : ep.node_namespace() + "/" + ep.node_name();
    }
  }

  static double avg(const std::deque<double> & d)
  {
    if (d.empty()) {return 0.0;}
    double s = 0.0;
    for (double v : d) {s += v;}
    return s / static_cast<double>(d.size());
  }
  static double stddev(const std::deque<double> & d)
  {
    if (d.size() < 2) {return 0.0;}
    const double m = avg(d);
    double s = 0.0;
    for (double v : d) {s += (v - m) * (v - m);}
    return std::sqrt(s / static_cast<double>(d.size() - 1));
  }

  void push_win(std::deque<double> & d, double v)
  {
    d.push_back(v);
    if (d.size() > window_) {d.pop_front();}
  }

  void on_tf(
    const tf2_msgs::msg::TFMessage & msg, const rclcpp::MessageInfo & info, bool is_static)
  {
    const int64_t t3 = clock_.now().nanoseconds();
    const auto & ri = info.get_rmw_message_info();
    const int64_t t1 = ri.source_timestamp;
    const int64_t t2 = ri.received_timestamp;
    const std::string gid = gid_hex(ri.publisher_gid);

    for (const auto & tf : msg.transforms) {
      if (tf.header.frame_id != parent_ || tf.child_frame_id != child_) {continue;}

      const int64_t t0 = rclcpp::Time(tf.header.stamp).nanoseconds();
      const bool latched = (t1 > 0 && t1 < node_start_ns_);

      // inter-arrival (t2 기준)
      double ia_ms = 0.0;
      if (last_arrival_ns_ != 0) {ia_ms = (t2 - last_arrival_ns_) / 1e6;}
      last_arrival_ns_ = t2;

      // 시퀀스 유실
      const int64_t seq = static_cast<int64_t>(ri.publication_sequence_number);
      if (seq != kInvalidSeq) {
        const uint64_t useq = ri.publication_sequence_number;
        if (has_seq_ && useq > last_seq_ + 1) {lost_ += (useq - last_seq_ - 1);}
        last_seq_ = useq; has_seq_ = true;
      }
      ++count_;

      const double transport_ms = (t1 > 0 && t2 > 0) ? (t2 - t1) / 1e6 : 0.0;
      // 롤링 윈도우 갱신 (static latched 백로그는 전송 통계 오염 → 제외)
      if (ia_ms > 0.0 && !is_static) {push_win(ia_win_, ia_ms);}
      if (!latched && t1 > 0 && t2 > 0) {push_win(tr_win_, transport_ms);}

      // decimate: 발행만 솎음(측정/카운트는 매 메시지)
      if ((++pub_counter_ % static_cast<uint64_t>(decimate_)) != 0) {continue;}

      w_tf_monitor_msgs::msg::TfProbeSample s;
      s.stamp = tf.header.stamp;
      s.edge = edge_;
      if (auto it = gid_node_.find(gid); it != gid_node_.end()) {s.publisher_node = it->second;}
      else {s.publisher_node = "(unknown)";}
      s.gid = gid.substr(0, 8);
      s.seq = (seq != kInvalidSeq) ? ri.publication_sequence_number : 0;
      s.static_tf = is_static;
      s.latched = latched;

      s.inter_arrival_ms = ia_ms;
      s.inst_hz = (ia_ms > 0.0) ? 1000.0 / ia_ms : 0.0;
      s.pub_pipeline_ms = (!latched && t0 > 0 && t1 > 0) ? (t1 - t0) / 1e6 : 0.0;
      s.transport_ms = (!latched) ? transport_ms : 0.0;
      s.executor_ms = (t2 > 0) ? (t3 - t2) / 1e6 : 0.0;
      s.total_ms = (!latched && t0 > 0) ? (t3 - t0) / 1e6 : 0.0;

      const double ia_avg = avg(ia_win_);
      s.rate_hz_avg = (ia_avg > 0.0) ? 1000.0 / ia_avg : 0.0;
      s.rate_jitter_ms = stddev(ia_win_);
      s.transport_avg_ms = avg(tr_win_);
      s.transport_max_ms = tr_win_.empty()
        ? 0.0 : *std::max_element(tr_win_.begin(), tr_win_.end());
      s.count = count_;
      s.lost = lost_;

      pub_->publish(s);
    }
  }

  // 파라미터
  std::string parent_, child_, edge_, tf_topic_, tf_static_topic_;
  size_t window_ {100};
  int decimate_ {1};

  rclcpp::Clock clock_ {RCL_SYSTEM_TIME};
  int64_t node_start_ns_ {0};

  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr sub_tf_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr sub_static_;
  rclcpp::Publisher<w_tf_monitor_msgs::msg::TfProbeSample>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr gid_timer_;

  std::unordered_map<std::string, std::string> gid_node_;
  int64_t last_arrival_ns_ {0};
  uint64_t last_seq_ {0};
  bool has_seq_ {false};
  uint64_t count_ {0};
  uint64_t lost_ {0};
  uint64_t pub_counter_ {0};
  std::deque<double> ia_win_;
  std::deque<double> tr_win_;
};

}  // namespace tf_monitor

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<tf_monitor::TfProbe>());
  rclcpp::shutdown();
  return 0;
}
