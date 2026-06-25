// Copyright 2026
// tf_monitor - Phase 1 (Core + T0) 구현

#include "tf_monitor/tf_monitor_node.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

namespace tf_monitor
{

using std::placeholders::_1;
using std::placeholders::_2;
namespace
{
constexpr int64_t kInvalidSeq = -1;  // RMW_MESSAGE_INFO_INVALID_SEQUENCE_NUMBER 대용 비교
}

TfMonitorNode::TfMonitorNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("tf_monitor", options)
{
  tf_topic_ = declare_parameter<std::string>("tf_topic", "/tf");
  tf_static_topic_ = declare_parameter<std::string>("tf_static_topic", "/tf_static");
  qos_depth_ = declare_parameter<int>("qos_depth", 100);
  report_period_sec_ = declare_parameter<double>("report_period_sec", 2.0);
  window_size_ = static_cast<std::size_t>(declare_parameter<int>("window_size", 512));
  sample_rate_ = declare_parameter<int>("sample_rate", 1);
  if (sample_rate_ < 1) {sample_rate_ = 1;}

  // /tf : 실측 QoS (RELIABLE / KEEP_LAST(100) / VOLATILE)
  auto tf_qos = rclcpp::QoS(rclcpp::KeepLast(static_cast<size_t>(qos_depth_)))
    .reliable().durability_volatile();
  // /tf_static : TRANSIENT_LOCAL 이어야 late-join 시 기존 static TF를 받는다 (R4)
  auto static_qos = rclcpp::QoS(rclcpp::KeepLast(static_cast<size_t>(qos_depth_)))
    .reliable().transient_local();

  sub_tf_ = create_subscription<tf2_msgs::msg::TFMessage>(
    tf_topic_, tf_qos,
    [this](const tf2_msgs::msg::TFMessage & msg, const rclcpp::MessageInfo & info) {
      this->on_tf(msg, info, false);
    });

  sub_tf_static_ = create_subscription<tf2_msgs::msg::TFMessage>(
    tf_static_topic_, static_qos,
    [this](const tf2_msgs::msg::TFMessage & msg, const rclcpp::MessageInfo & info) {
      this->on_tf(msg, info, true);
    });

  pub_diag_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
  node_start_ns_ = system_clock_.now().nanoseconds();

  using namespace std::chrono_literals;
  report_timer_ = create_wall_timer(
    std::chrono::duration<double>(report_period_sec_),
    std::bind(&TfMonitorNode::report, this));
  gid_timer_ = create_wall_timer(1s, std::bind(&TfMonitorNode::refresh_gid_map, this));

  RCLCPP_INFO(
    get_logger(),
    "tf_monitor 시작: tf=%s tf_static=%s depth=%d report=%.1fs window=%zu sample_rate=%d",
    tf_topic_.c_str(), tf_static_topic_.c_str(), qos_depth_,
    report_period_sec_, window_size_, sample_rate_);
}

void TfMonitorNode::on_tf(
  const tf2_msgs::msg::TFMessage & msg, const rclcpp::MessageInfo & info, bool is_static)
{
  // 오버헤드 가드: sample_rate_ 개당 1개만 처리 (T0)
  if ((++msg_counter_ % static_cast<uint64_t>(sample_rate_)) != 0) {
    return;
  }

  const auto & rmw_info = info.get_rmw_message_info();
  const int64_t t1 = rmw_info.source_timestamp;     // publisher가 put 호출 (ns, system)
  const int64_t t2 = rmw_info.received_timestamp;   // 로컬 수신 (ns, system)
  const int64_t t3 = system_clock_.now().nanoseconds();  // executor 전달 시각
  const std::string gid = gid_to_hex(rmw_info.publisher_gid);

  // ---- publisher(GID) 단위: 시퀀스 유실 ----
  auto & ps = pubs_[gid];
  ps.gid_hex = gid;
  if (auto it = gid_node_.find(gid); it != gid_node_.end()) {
    ps.node_name = it->second;
  }
  ++ps.received;

  const int64_t seq = static_cast<int64_t>(rmw_info.publication_sequence_number);
  if (seq != kInvalidSeq) {
    const uint64_t useq = rmw_info.publication_sequence_number;
    if (ps.has_seq && useq > ps.last_seq + 1) {
      ps.lost += (useq - ps.last_seq - 1);
    }
    ps.last_seq = useq;
    ps.has_seq = true;
  }

  // transient_local latched 백로그(구독 전에 발행된 메시지)는 전송지연·발행지연
  // 통계에서 제외한다. 그래프 등록·count·executor 지연은 유효하므로 유지.
  const bool latched_backlog = (t1 > 0 && t1 < node_start_ns_);

  // 지연 분해는 ms 단위 double 로 저장
  const double transport_ms = (t1 > 0 && t2 > 0) ? (t2 - t1) / 1e6 : 0.0;

  // ---- edge(parent->child) 단위 ----
  for (const auto & tf : msg.transforms) {
    const std::string edge = tf.header.frame_id + "->" + tf.child_frame_id;
    const int64_t t0 = rclcpp::Time(tf.header.stamp).nanoseconds();

    auto it = edges_.find(edge);
    if (it == edges_.end()) {
      it = edges_.emplace(edge, EdgeStat{}).first;
      // 윈도우 크기 반영 위해 RunningStat 재구성
      it->second.interarrival_ms = RunningStat(window_size_);
      it->second.transport_ms = RunningStat(window_size_);
      it->second.pub_pipeline_ms = RunningStat(window_size_);
      it->second.executor_ms = RunningStat(window_size_);
    }
    auto & es = it->second;
    es.is_static = is_static;
    es.authorities.insert(gid);
    ++es.count;
    ps.edges.insert(edge);

    if (es.last_arrival_ns != 0) {
      es.interarrival_ms.add((t2 - es.last_arrival_ns) / 1e6);
    }
    es.last_arrival_ns = t2;

    if (!latched_backlog && t1 > 0 && t2 > 0) {es.transport_ms.add(transport_ms);}
    if (!latched_backlog && t0 > 0 && t1 > 0) {es.pub_pipeline_ms.add((t1 - t0) / 1e6);}
    if (t2 > 0) {es.executor_ms.add((t3 - t2) / 1e6);}
  }

  if (!latched_backlog && transport_ms != 0.0) {ps.transport_ms.add(transport_ms);}
  if (t2 > 0) {ps.executor_ms.add((t3 - t2) / 1e6);}
}

void TfMonitorNode::refresh_gid_map()
{
  auto collect = [this](const std::string & topic) {
      for (const auto & ep : get_publishers_info_by_topic(topic)) {
        gid_node_[gid_to_hex(ep.endpoint_gid())] =
          ep.node_namespace() == "/" ?
          ep.node_name() : (ep.node_namespace() + "/" + ep.node_name());
      }
    };
  collect(tf_topic_);
  collect(tf_static_topic_);

  // 이미 본 publisher의 이름도 갱신
  for (auto & [gid, ps] : pubs_) {
    if (auto it = gid_node_.find(gid); it != gid_node_.end()) {
      ps.node_name = it->second;
    }
  }
}

void TfMonitorNode::report()
{
  std::ostringstream oss;
  oss << "\n===== tf_monitor report =====\n";
  oss << "[publishers]\n";
  for (const auto & [gid, ps] : pubs_) {
    const double loss_pct = (ps.received + ps.lost) > 0
      ? 100.0 * static_cast<double>(ps.lost) / static_cast<double>(ps.received + ps.lost)
      : 0.0;
    char buf[512];
    std::snprintf(
      buf, sizeof(buf),
      "  %-28s gid=%s msgs=%lu lost=%lu(%.2f%%) edges=%zu "
      "transport[ms] mean=%.2f p95=%.2f max=%.2f | exec mean=%.2f\n",
      ps.node_name.c_str(), gid.substr(0, 12).c_str(),
      static_cast<unsigned long>(ps.received), static_cast<unsigned long>(ps.lost), loss_pct,
      ps.edges.size(),
      ps.transport_ms.mean(), ps.transport_ms.percentile(0.95), ps.transport_ms.max(),
      ps.executor_ms.mean());
    oss << buf;
  }

  oss << "[edges]\n";
  for (const auto & [edge, es] : edges_) {
    const double mean_dt = es.interarrival_ms.mean();
    const double hz = mean_dt > 0.0 ? 1000.0 / mean_dt : 0.0;
    char buf[640];
    std::snprintf(
      buf, sizeof(buf),
      "  %-40s %s rate=%.1fHz jitter=%.2fms n=%lu auth=%zu | "
      "pub[ms]=%.2f transport=%.2f exec=%.2f\n",
      edge.c_str(), es.is_static ? "[static]" : "[dyn]   ", hz,
      es.interarrival_ms.stddev(), static_cast<unsigned long>(es.count),
      es.authorities.size(),
      es.pub_pipeline_ms.mean(), es.transport_ms.mean(), es.executor_ms.mean());
    oss << buf;
    // R5 단서: 같은 edge를 2개 이상 authority가 발행하면 충돌 후보.
    // 누가 냈는지(노드명+GID)와 로컬/원격 추정(transport 부호)을 함께 출력한다.
    if (es.authorities.size() > 1) {
      oss << "    [WARN] edge authority 충돌: " << es.authorities.size()
          << "개 publisher가 동일 child frame 발행\n";
      for (const auto & a : es.authorities) {
        std::string name = "(unknown)";
        double tmean = 0.0;
        bool have_t = false;
        if (auto pit = pubs_.find(a); pit != pubs_.end()) {
          name = pit->second.node_name;
          have_t = pit->second.transport_ms.count() > 0;
          tmean = pit->second.transport_ms.mean();
        }
        char lb[256];
        const char * loc = !have_t ? "?" : (std::abs(tmean) > 5.0 ? "원격 추정" : "로컬 추정");
        std::snprintf(
          lb, sizeof(lb), "        - %-24s gid=%s transport=%.2fms (%s)\n",
          name.c_str(), a.substr(0, 12).c_str(), tmean, loc);
        oss << lb;
      }
    }
  }
  RCLCPP_INFO(get_logger(), "%s", oss.str().c_str());

  // DiagnosticArray (T1 미리보기) — edge별 요약 status
  diagnostic_msgs::msg::DiagnosticArray da;
  da.header.stamp = now();
  for (const auto & [edge, es] : edges_) {
    diagnostic_msgs::msg::DiagnosticStatus st;
    st.name = "tf_monitor/edge/" + edge;
    st.hardware_id = es.is_static ? "static" : "dynamic";
    const double mean_dt = es.interarrival_ms.mean();
    const double hz = mean_dt > 0.0 ? 1000.0 / mean_dt : 0.0;
    st.level = (es.authorities.size() > 1)
      ? diagnostic_msgs::msg::DiagnosticStatus::WARN
      : diagnostic_msgs::msg::DiagnosticStatus::OK;
    auto kv = [&st](const std::string & k, double v) {
        diagnostic_msgs::msg::KeyValue p; p.key = k;
        p.value = std::to_string(v); st.values.push_back(p);
      };
    kv("rate_hz", hz);
    kv("jitter_ms", es.interarrival_ms.stddev());
    kv("transport_ms_mean", es.transport_ms.mean());
    kv("transport_ms_p95", es.transport_ms.percentile(0.95));
    kv("pub_pipeline_ms_mean", es.pub_pipeline_ms.mean());
    kv("executor_ms_mean", es.executor_ms.mean());
    // 충돌 시 당사자(노드명+GID)를 KeyValue로 노출 → rqt 등에서 누가 충돌냈는지 확인
    int ai = 0;
    for (const auto & a : es.authorities) {
      std::string name = "(unknown)";
      if (auto pit = pubs_.find(a); pit != pubs_.end()) {name = pit->second.node_name;}
      diagnostic_msgs::msg::KeyValue p;
      p.key = "authority_" + std::to_string(ai++);
      p.value = name + " (gid=" + a.substr(0, 12) + ")";
      st.values.push_back(p);
    }
    st.message = std::to_string(es.authorities.size()) + " authority";
    da.status.push_back(st);
  }
  pub_diag_->publish(da);
}

std::string TfMonitorNode::gid_to_hex(const rmw_gid_t & gid)
{
  std::ostringstream oss;
  for (size_t i = 0; i < RMW_GID_STORAGE_SIZE; ++i) {
    oss << std::hex << std::setw(2) << std::setfill('0')
        << static_cast<int>(gid.data[i]);
  }
  return oss.str();
}

std::string TfMonitorNode::gid_to_hex(const std::array<uint8_t, RMW_GID_STORAGE_SIZE> & gid)
{
  std::ostringstream oss;
  for (size_t i = 0; i < RMW_GID_STORAGE_SIZE; ++i) {
    oss << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(gid[i]);
  }
  return oss.str();
}

}  // namespace tf_monitor
