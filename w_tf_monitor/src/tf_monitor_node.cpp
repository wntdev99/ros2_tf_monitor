// Copyright 2026
// tf_monitor - Phase 1 (Core + T0) 구현

#include "tf_monitor/tf_monitor_node.hpp"

#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <iomanip>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "tf2/exceptions.h"
#include "tf2/time.h"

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

  // Phase 2: lookup SLA 목록 "target:source[:expected_ms]"
  quat_tol_ = declare_parameter<double>("quat_tolerance", 0.01);
  future_tol_ms_ = declare_parameter<double>("future_tolerance_ms", 100.0);
  stale_warn_ms_ = declare_parameter<double>("stale_warn_ms", 500.0);
  const auto lk = declare_parameter<std::vector<std::string>>(
    "lookups", std::vector<std::string>{});
  for (const auto & spec : lk) {
    const auto p1 = spec.find(':');
    if (p1 == std::string::npos) {
      RCLCPP_WARN(get_logger(), "lookup 형식 오류(무시): %s", spec.c_str());
      continue;
    }
    const auto p2 = spec.find(':', p1 + 1);
    const std::string target = spec.substr(0, p1);
    const std::string source = (p2 == std::string::npos)
      ? spec.substr(p1 + 1) : spec.substr(p1 + 1, p2 - p1 - 1);
    double expected = 0.0;
    if (p2 != std::string::npos) {
      try {expected = std::stod(spec.substr(p2 + 1));} catch (...) {expected = 0.0;}
    }
    lookups_.emplace_back(target, source, expected);
  }

  // Phase 3: Transport 진단
  transport_diag_ = declare_parameter<bool>("transport_diag", true);
  router_port_ = declare_parameter<int>("router_port", 7447);
  queue_warn_bytes_ = declare_parameter<int>("queue_warn_bytes", 4096);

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

  // ---- 스트림(GID × edge) 단위 ----
  for (const auto & tf : msg.transforms) {
    const std::string edge = tf.header.frame_id + "->" + tf.child_frame_id;
    const std::string key = gid + "|" + edge;
    const int64_t t0 = rclcpp::Time(tf.header.stamp).nanoseconds();

    auto it = streams_.find(key);
    if (it == streams_.end()) {
      it = streams_.emplace(key, StreamStat{}).first;
      auto & s0 = it->second;
      s0.gid = gid;
      s0.edge = edge;
      // 윈도우 크기 반영 위해 RunningStat 재구성
      s0.interarrival_ms = RunningStat(window_size_);
      s0.transport_ms = RunningStat(window_size_);
      s0.pub_pipeline_ms = RunningStat(window_size_);
      s0.executor_ms = RunningStat(window_size_);
    }
    auto & s = it->second;
    s.is_static = is_static;
    ++s.count;
    ps.edges.insert(edge);

    // 값 유효성 검사 (R5) + tf2 버퍼 적재
    const auto & tr = tf.transform;
    const bool finite =
      std::isfinite(tr.translation.x) && std::isfinite(tr.translation.y) &&
      std::isfinite(tr.translation.z) && std::isfinite(tr.rotation.x) &&
      std::isfinite(tr.rotation.y) && std::isfinite(tr.rotation.z) &&
      std::isfinite(tr.rotation.w);
    if (!finite) {
      ++s.invalid_count;
    } else {
      const double qn = std::sqrt(
        tr.rotation.x * tr.rotation.x + tr.rotation.y * tr.rotation.y +
        tr.rotation.z * tr.rotation.z + tr.rotation.w * tr.rotation.w);
      if (std::abs(qn - 1.0) > quat_tol_) {++s.denorm_count;}
      // 유한한 transform만 버퍼에 적재 (lookup·트리 구성에 사용)
      try {
        buffer_.setTransform(tf, ps.node_name, is_static);
      } catch (const tf2::TransformException &) {
        // 빈 frame_id, self-transform 등 → 무시(그래프 분석은 streams_로 별도 수행)
      }
    }
    // 미래시각(header.stamp가 수신 시각보다 미래)
    if (t0 > 0 && t3 > 0) {
      const double future_ms = (t0 - t3) / 1e6;
      if (future_ms > future_tol_ms_) {
        ++s.future_count;
        s.max_future_ms = std::max(s.max_future_ms, future_ms);
      }
    }

    // rate/jitter는 동적 스트림만. static은 주기가 무의미(latched 1회).
    if (!is_static && s.last_arrival_ns != 0) {
      const double dt = (t2 - s.last_arrival_ns) / 1e6;
      s.interarrival_ms.add(dt);
      s.iv_interarrival.add(dt);
    }
    s.last_arrival_ns = t2;

    if (!latched_backlog && t1 > 0 && t2 > 0) {
      s.transport_ms.add(transport_ms);
      s.iv_transport.add(transport_ms);
    }
    if (!latched_backlog && t0 > 0 && t1 > 0) {
      const double pp = (t1 - t0) / 1e6;
      s.pub_pipeline_ms.add(pp);
      s.iv_pub_pipeline.add(pp);
    }
    if (t2 > 0) {
      const double ex = (t3 - t2) / 1e6;
      s.executor_ms.add(ex);
      s.iv_executor.add(ex);
    }
  }

  if (!latched_backlog && transport_ms != 0.0) {ps.transport_ms.add(transport_ms);}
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
  // edge -> 이 edge를 발행한 GID 목록 (충돌 판정용)
  std::map<std::string, std::vector<std::string>> edge_auth;
  for (const auto & [key, s] : streams_) {
    edge_auth[s.edge].push_back(s.gid);
  }

  std::ostringstream oss;
  oss << "\n===== tf_monitor report =====\n";

  // [publishers] — GID별 유실/오프셋(transport min)/transport 지터(stddev=오프셋불변)
  oss << "[publishers] off≈transport min = 시계오프셋 추정\n";
  for (const auto & [gid, ps] : pubs_) {
    const double loss_pct = (ps.received + ps.lost) > 0
      ? 100.0 * static_cast<double>(ps.lost) / static_cast<double>(ps.received + ps.lost)
      : 0.0;
    char buf[512];
    std::snprintf(
      buf, sizeof(buf),
      "  %-24s g=%s msgs=%lu lost=%lu(%.2f%%) edges=%zu | "
      "transport off≈%.2f jit=%.2f p95=%.2f ms\n",
      ps.node_name.c_str(), gid.substr(0, 8).c_str(),
      static_cast<unsigned long>(ps.received), static_cast<unsigned long>(ps.lost), loss_pct,
      ps.edges.size(),
      ps.transport_ms.min(), ps.transport_ms.stddev(), ps.transport_ms.percentile(0.95));
    oss << buf;
  }

  // [streams] — (GID×edge)별 rate/지터 + 레이어별 mean±지터 p95. T는 오프셋(min) 함께.
  oss << "[streams]  T=transport P=pub E=executor  (mean±jit p95 / off=min)\n";
  for (const auto & [key, s] : streams_) {
    std::string nodename = "(unknown)";
    if (auto pit = pubs_.find(s.gid); pit != pubs_.end()) {nodename = pit->second.node_name;}

    char ratebuf[64];
    if (s.is_static) {
      std::snprintf(ratebuf, sizeof(ratebuf), "static        ");
    } else {
      const double dt = s.interarrival_ms.mean();
      const double hz = dt > 0.0 ? 1000.0 / dt : 0.0;
      std::snprintf(ratebuf, sizeof(ratebuf), "%.1fHz jit=%.2f", hz, s.interarrival_ms.stddev());
    }
    char buf[768];
    std::snprintf(
      buf, sizeof(buf),
      "  %-38s %-16s g=%s n=%-5lu %s | "
      "T=%.2f±%.2f p95=%.2f off=%.2f | P=%.2f±%.2f | E=%.2f±%.2f\n",
      s.edge.c_str(), nodename.c_str(), s.gid.substr(0, 8).c_str(),
      static_cast<unsigned long>(s.count), ratebuf,
      s.transport_ms.mean(), s.transport_ms.stddev(), s.transport_ms.percentile(0.95),
      s.transport_ms.min(),
      s.pub_pipeline_ms.mean(), s.pub_pipeline_ms.stddev(),
      s.executor_ms.mean(), s.executor_ms.stddev());
    oss << buf;
  }

  // [conflicts] — 같은 edge를 2개 이상 GID가 발행 (R5)
  bool any_conflict = false;
  for (const auto & [edge, gids] : edge_auth) {
    if (gids.size() <= 1) {continue;}
    if (!any_conflict) {
      oss << "[conflicts] 동일 child frame을 복수 publisher가 발행\n";
      any_conflict = true;
    }
    oss << "  [WARN] " << edge << " : " << gids.size() << "개 authority\n";
    for (const auto & g : gids) {
      std::string name = "(unknown)";
      double off = 0.0;
      bool have = false;
      if (auto pit = pubs_.find(g); pit != pubs_.end()) {
        name = pit->second.node_name;
        have = pit->second.transport_ms.count() > 0;
        off = pit->second.transport_ms.min();
      }
      char lb[256];
      const char * loc = !have ? "?" : (std::abs(off) > 5.0 ? "원격(오프셋)" : "로컬");
      std::snprintf(
        lb, sizeof(lb), "        - %-24s g=%s off≈%.2fms (%s)\n",
        name.c_str(), g.substr(0, 8).c_str(), off, loc);
      oss << lb;
    }
  }

  // [graph] 트리 예외 (R5) + 값 유효성 경고
  analyze_graph(oss);

  // DiagnosticArray — 스트림별 status + 충돌 edge는 WARN
  diagnostic_msgs::msg::DiagnosticArray da;
  da.header.stamp = now();
  for (auto & [key, s] : streams_) {
    diagnostic_msgs::msg::DiagnosticStatus st;
    std::string nodename = "(unknown)";
    if (auto pit = pubs_.find(s.gid); pit != pubs_.end()) {nodename = pit->second.node_name;}
    st.name = "tf_monitor/" + s.edge + " [" + s.gid.substr(0, 8) + "]";
    st.hardware_id = nodename;
    const bool conflict = edge_auth[s.edge].size() > 1;
    st.level = conflict ? diagnostic_msgs::msg::DiagnosticStatus::WARN
      : diagnostic_msgs::msg::DiagnosticStatus::OK;
    auto kv = [&st](const std::string & k, double v) {
        diagnostic_msgs::msg::KeyValue p; p.key = k;
        p.value = std::to_string(v); st.values.push_back(p);
      };
    // ── 누적(cumulative): 시작부터 전체. 장기 추세용. ──
    if (!s.is_static) {
      const double dt = s.interarrival_ms.mean();
      kv("rate_hz", dt > 0.0 ? 1000.0 / dt : 0.0);
      kv("rate_jitter_ms", s.interarrival_ms.stddev());
    }
    kv("transport_mean_ms", s.transport_ms.mean());
    kv("transport_jitter_ms", s.transport_ms.stddev());
    kv("transport_p95_ms", s.transport_ms.percentile(0.95));
    kv("clock_offset_ms", s.transport_ms.min());
    kv("pub_pipeline_mean_ms", s.pub_pipeline_ms.mean());
    kv("pub_pipeline_jitter_ms", s.pub_pipeline_ms.stddev());
    kv("executor_mean_ms", s.executor_ms.mean());
    kv("executor_jitter_ms", s.executor_ms.stddev());
    // ── 구간(interval): 직전 report 이후만. 이 값을 plot하면 매 순간 spike가 보인다. ──
    kv("iv_n", static_cast<double>(s.iv_transport.count()));
    if (!s.is_static) {
      const double idt = s.iv_interarrival.mean();
      kv("iv_rate_hz", idt > 0.0 ? 1000.0 / idt : 0.0);
      kv("iv_rate_jitter_ms", s.iv_interarrival.stddev());
    }
    kv("iv_transport_mean_ms", s.iv_transport.mean());
    kv("iv_transport_max_ms", s.iv_transport.max());      // ← spike 감지 핵심
    kv("iv_transport_jitter_ms", s.iv_transport.stddev());
    kv("iv_pub_pipeline_max_ms", s.iv_pub_pipeline.max());
    kv("iv_executor_max_ms", s.iv_executor.max());
    st.message = s.is_static ? "static" : "dynamic";
    if (conflict) {
      st.message += " | CONFLICT: " + std::to_string(edge_auth[s.edge].size()) + " authorities";
    }
    da.status.push_back(st);

    // 구간 통계 리셋 → 다음 report는 새 구간만 집계
    s.iv_interarrival.reset();
    s.iv_transport.reset();
    s.iv_pub_pipeline.reset();
    s.iv_executor.reset();
  }

  // [lookups] lookup SLA (R6) — 텍스트 + DiagnosticArray 양쪽에 기록
  check_lookups(oss, da);

  // [transport] 소켓 진단 (R7) — Send-Q/Recv-Q·RTT·retrans·로컬/원격
  if (transport_diag_) {check_transport(oss, da);}

  RCLCPP_INFO(get_logger(), "%s", oss.str().c_str());
  pub_diag_->publish(da);
}

void TfMonitorNode::analyze_graph(std::ostringstream & oss)
{
  // streams_ 의 edge들로 트리 구조 구성 (parent->child)
  std::map<std::string, std::set<std::string>> child_parents;  // child -> {parent}
  std::map<std::string, std::set<std::string>> children;       // parent -> {child} (사이클용)
  std::set<std::string> frames, has_parent;
  for (const auto & [key, s] : streams_) {
    const auto pos = s.edge.find("->");
    if (pos == std::string::npos) {continue;}
    const std::string parent = s.edge.substr(0, pos);
    const std::string child = s.edge.substr(pos + 2);
    child_parents[child].insert(parent);
    children[parent].insert(child);
    frames.insert(parent);
    frames.insert(child);
    has_parent.insert(child);
  }

  std::vector<std::string> roots;
  for (const auto & f : frames) {
    if (has_parent.find(f) == has_parent.end()) {roots.push_back(f);}
  }

  oss << "[graph] frames=" << frames.size() << " roots=" << roots.size() << "\n";
  for (const auto & r : roots) {oss << "    root: " << r << "\n";}
  if (roots.size() > 1) {
    oss << "    [WARN] 루트 2개 이상 → 트리 분리(forest)/끊김 의심\n";
  } else if (roots.empty() && !frames.empty()) {
    oss << "    [WARN] 루트 없음 → 사이클 의심\n";
  }

  // 다중 부모: 한 child에 parent가 2개 이상 (TF 트리 위반)
  for (const auto & [child, parents] : child_parents) {
    if (parents.size() > 1) {
      oss << "    [WARN] 다중 부모: " << child << " <- ";
      for (const auto & p : parents) {oss << p << " ";}
      oss << "(TF 트리 위반)\n";
    }
  }

  // 사이클 탐지 (DFS, back-edge)
  std::map<std::string, int> color;  // 0=미방문 1=스택 2=완료
  std::function<bool(const std::string &)> dfs =
    [&](const std::string & u) -> bool {
      color[u] = 1;
      auto it = children.find(u);
      if (it != children.end()) {
        for (const auto & v : it->second) {
          if (color[v] == 1) {
            oss << "    [WARN] 사이클 감지: " << u << " -> " << v << "\n";
            return true;
          }
          if (color[v] == 0 && dfs(v)) {return true;}
        }
      }
      color[u] = 2;
      return false;
    };
  for (const auto & f : frames) {
    if (color[f] == 0 && dfs(f)) {break;}
  }

  // 값 유효성 경고 (NaN/Inf, 비정규화 쿼터니언, 미래시각)
  for (const auto & [key, s] : streams_) {
    if (s.invalid_count == 0 && s.denorm_count == 0 && s.future_count == 0) {continue;}
    char buf[384];
    std::snprintf(
      buf, sizeof(buf),
      "    [WARN] %s : nan/inf=%lu denorm_quat=%lu future=%lu(max %.1fms)\n",
      s.edge.c_str(),
      static_cast<unsigned long>(s.invalid_count),
      static_cast<unsigned long>(s.denorm_count),
      static_cast<unsigned long>(s.future_count), s.max_future_ms);
    oss << buf;
  }
}

void TfMonitorNode::check_lookups(
  std::ostringstream & oss, diagnostic_msgs::msg::DiagnosticArray & da)
{
  if (lookups_.empty()) {return;}
  oss << "[lookups] compute=계산시간(로컬) staleness=now-데이터시각\n";
  const int64_t now_ns = system_clock_.now().nanoseconds();

  for (const auto & [target, source, expected] : lookups_) {
    diagnostic_msgs::msg::DiagnosticStatus st;
    st.name = "tf_monitor/lookup/" + target + "<-" + source;
    st.hardware_id = "lookup";
    auto kv = [&st](const std::string & k, double v) {
        diagnostic_msgs::msg::KeyValue p; p.key = k;
        p.value = std::to_string(v); st.values.push_back(p);
      };

    double compute_us = 0.0;
    double staleness_ms = -1.0;
    std::string status;
    try {
      const auto c0 = std::chrono::steady_clock::now();
      const auto tfs = buffer_.lookupTransform(target, source, tf2::TimePointZero);
      const auto c1 = std::chrono::steady_clock::now();
      compute_us = std::chrono::duration<double, std::micro>(c1 - c0).count();

      const int64_t stamp_ns = rclcpp::Time(tfs.header.stamp).nanoseconds();
      // stamp==0 이면 static-only 체인 → staleness 무의미(0 처리)
      staleness_ms = (stamp_ns == 0) ? 0.0 : (now_ns - stamp_ns) / 1e6;
      const double limit = expected > 0.0 ? expected : stale_warn_ms_;
      const bool stale = staleness_ms > limit;
      status = stale ? "STALE" : "OK";
      st.level = stale ? diagnostic_msgs::msg::DiagnosticStatus::WARN
        : diagnostic_msgs::msg::DiagnosticStatus::OK;
    } catch (const tf2::TransformException & e) {
      status = std::string("BROKEN(") + e.what() + ")";
      st.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    }

    char buf[512];
    std::snprintf(
      buf, sizeof(buf),
      "  %-20s <- %-20s compute=%.1fus staleness=%.2fms exp=%.1fms [%s]\n",
      target.c_str(), source.c_str(), compute_us, staleness_ms, expected, status.c_str());
    oss << buf;

    kv("compute_us", compute_us);
    kv("staleness_ms", staleness_ms);
    kv("expected_ms", expected);
    st.message = status;
    da.status.push_back(st);
  }
}

void TfMonitorNode::check_transport(
  std::ostringstream & oss, diagnostic_msgs::msg::DiagnosticArray & da)
{
  // ss로 라우터 포트 관련 established 소켓 조회 (Send-Q/Recv-Q/rtt/retrans/process)
  const std::string cmd =
    "ss -tinpH state established '( sport = :" + std::to_string(router_port_) +
    " or dport = :" + std::to_string(router_port_) + " )' 2>/dev/null";
  FILE * fp = popen(cmd.c_str(), "r");
  if (fp == nullptr) {
    oss << "[transport] ss 실행 실패\n";
    return;
  }
  std::string out;
  std::array<char, 4096> chunk;
  size_t n = 0;
  while ((n = fread(chunk.data(), 1, chunk.size(), fp)) > 0) {out.append(chunk.data(), n);}
  pclose(fp);

  std::vector<std::string> lines;
  {
    std::string cur;
    for (const char c : out) {
      if (c == '\n') {lines.push_back(cur); cur.clear();} else {cur.push_back(c);}
    }
    if (!cur.empty()) {lines.push_back(cur);}
  }

  struct Sock
  {
    std::string peer, proc;
    long recvq {0};
    long sendq {0};
    double rtt {-1.0};
    long retrans {-1};
    bool remote {false};
  };
  std::vector<Sock> socks;
  auto is_ws = [](char c) {return c == ' ' || c == '\t';};

  for (size_t i = 0; i < lines.size();) {
    const std::string & l = lines[i];
    if (l.empty() || is_ws(l[0])) {++i; continue;}  // 헤더(소켓) 라인만 시작점

    std::vector<std::string> tok;
    std::string t;
    for (const char c : l) {
      if (is_ws(c)) {if (!t.empty()) {tok.push_back(t); t.clear();}} else {t.push_back(c);}
    }
    if (!t.empty()) {tok.push_back(t);}

    Sock s;
    // state 필터를 주면 ss는 State 컬럼을 생략한다. 첫 토큰이 숫자면 State 없음.
    // 컬럼: [State?] Recv-Q Send-Q Local Peer [users:...]
    const size_t base =
      (!tok.empty() && std::isdigit(static_cast<unsigned char>(tok[0][0]))) ? 0 : 1;
    if (tok.size() >= base + 4) {
      s.recvq = std::atol(tok[base].c_str());
      s.sendq = std::atol(tok[base + 1].c_str());
      s.peer = tok[base + 3];
    }
    // 프로세스: users:(("name",pid=NN,...))
    const auto up = l.find("users:((\"");
    if (up != std::string::npos) {
      const auto a = up + 9;
      const auto b = l.find('"', a);
      const std::string name = (b != std::string::npos) ? l.substr(a, b - a) : "?";
      std::string pid;
      const auto pp = l.find("pid=", (b == std::string::npos) ? a : b);
      if (pp != std::string::npos) {
        auto pe = pp + 4;
        while (pe < l.size() && std::isdigit(static_cast<unsigned char>(l[pe]))) {
          pid.push_back(l[pe]); ++pe;
        }
      }
      s.proc = name + "(" + pid + ")";
    } else {
      s.proc = "?";
    }
    // 로컬/원격 판별 (peer IP)
    s.remote = !(s.peer.find("127.0.0.1") != std::string::npos ||
      s.peer.find("::1") != std::string::npos ||
      s.peer.find("[::ffff:127.") != std::string::npos);
    // 연속(indented) 라인에서 rtt/retrans
    size_t j = i + 1;
    std::string info;
    while (j < lines.size() && !lines[j].empty() && is_ws(lines[j][0])) {
      info += " " + lines[j]; ++j;
    }
    const auto rp = info.find("rtt:");
    if (rp != std::string::npos) {s.rtt = std::atof(info.c_str() + rp + 4);}
    const auto xp = info.find("retrans:");
    if (xp != std::string::npos) {
      const auto slash = info.find('/', xp);
      if (slash != std::string::npos) {s.retrans = std::atol(info.c_str() + slash + 1);}
    }
    socks.push_back(s);
    i = j;
  }

  if (socks.empty()) {
    oss << "[transport] 라우터(:" << router_port_ << ") 관련 소켓 없음 (권한/포트 확인)\n";
    return;
  }

  oss << "[transport] zenoh :" << router_port_ << " established 소켓 " << socks.size()
      << "개 (Q=바이트, rtt/retrans=커널)\n";
  for (const auto & s : socks) {
    char buf[384];
    std::snprintf(
      buf, sizeof(buf),
      "  %-26s %-4s peer=%-26s RecvQ=%ld SendQ=%ld rtt=%.2fms retrans=%ld\n",
      s.proc.c_str(), s.remote ? "원격" : "로컬", s.peer.c_str(),
      s.recvq, s.sendq, s.rtt, s.retrans);
    oss << buf;
    const bool q_warn = (s.sendq > queue_warn_bytes_ || s.recvq > queue_warn_bytes_);
    if (q_warn) {
      oss << "    [WARN] 큐 적체(>" << queue_warn_bytes_ << "B) → 전송/수신 병목 의심\n";
    }

    diagnostic_msgs::msg::DiagnosticStatus st;
    st.name = "tf_monitor/socket/" + s.proc + (s.remote ? " [remote]" : " [local]");
    st.hardware_id = s.peer;
    st.level = q_warn ? diagnostic_msgs::msg::DiagnosticStatus::WARN
      : diagnostic_msgs::msg::DiagnosticStatus::OK;
    auto kv = [&st](const std::string & k, double v) {
        diagnostic_msgs::msg::KeyValue p; p.key = k;
        p.value = std::to_string(v); st.values.push_back(p);
      };
    kv("recv_q_bytes", static_cast<double>(s.recvq));
    kv("send_q_bytes", static_cast<double>(s.sendq));
    kv("rtt_ms", s.rtt);
    kv("retrans_total", static_cast<double>(s.retrans));
    st.message = s.remote ? "remote" : "local";
    da.status.push_back(st);
  }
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
