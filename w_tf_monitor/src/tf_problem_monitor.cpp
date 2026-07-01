// Copyright 2026
// tf_problem_monitor — TF 문제 감지/통지 노드 (collision · static · dynamic).
//
// 설계: DESIGN_problem_topics.md
//  - 상태는 배열 스냅샷(latched, 매 주기=하트비트)으로 토픽 발행, 이력은 서비스로 조회.
//  - 동적 판정 = 학습 nominal(per-stream warmup, freeze)로부터의 절대 마진 이탈.
//  - delay = pub+transport(=t2-t0). exec(t3-t2)는 모니터 자신 기준이라 판정 제외·진단 첨부.
//  - clock offset은 판정에서 상쇄(편차 비교), 표시값만 min(t2-t1)로 자동 보정.
//  - 디바운스로 떨림 방지, 프레임 churn은 last-seen 만료.
//
// 본 노드는 ss/popen을 쓰지 않으므로 단일 스레드 executor로도 블로킹이 없다.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rmw/types.h"
#include "tf2/buffer_core.h"
#include "tf2/time.h"
#include "tf2_msgs/msg/tf_message.hpp"

#include "w_tf_monitor_msgs/msg/tf_problem.hpp"
#include "w_tf_monitor_msgs/msg/tf_problem_set.hpp"
#include "w_tf_monitor_msgs/msg/tf_stream_telemetry.hpp"
#include "w_tf_monitor_msgs/msg/tf_telemetry.hpp"
#include "w_tf_monitor_msgs/srv/get_problem_history.hpp"

namespace tf_monitor
{

namespace M = w_tf_monitor_msgs::msg;
using Problem = M::TfProblem;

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

// 카테고리: 토픽/총카운트 분류용
enum class Cat { Collision, Static, Dynamic };

Cat cat_of(uint8_t type)
{
  switch (type) {
    case Problem::TYPE_COLLISION: return Cat::Collision;
    case Problem::TYPE_STATIC_LOST:
    case Problem::TYPE_STATIC_CHANGED:
    case Problem::TYPE_STATIC_MISSING: return Cat::Static;
    default: return Cat::Dynamic;
  }
}
}  // namespace

// 스트림(GID × edge) 단위 측정/학습 상태
struct StreamStat
{
  std::string gid, edge, node;
  bool is_static {false};
  int64_t first_seen_ns {0};
  int64_t last_seen_ns {0};

  // 현재 주기 누적 (report마다 리셋)
  uint32_t count_period {0};
  double pub_max {0.0}, tr_max {0.0}, exec_max {0.0}, total_max {0.0}, delay_max {0.0};

  // 워밍업 학습 (learned 전까지 누적)
  uint32_t warmup_count {0};
  double warmup_delay_sum {0.0};
  uint32_t warmup_delay_n {0};
  bool learned {false};
  double nominal_hz {0.0};
  double nominal_delay_ms {0.0};
};

// 문제 레지스트리 항목 (스냅샷 메시지 + 디바운스 카운터)
struct ProblemRec
{
  Problem p;
  uint32_t bad {0};
  uint32_t good {0};
};

class TfProblemMonitor : public rclcpp::Node
{
public:
  TfProblemMonitor()
  : rclcpp::Node("tf_problem_monitor")
  {
    tf_topic_ = declare_parameter<std::string>("tf_topic", "/tf");
    tf_static_topic_ = declare_parameter<std::string>("tf_static_topic", "/tf_static");
    const int depth = declare_parameter<int>("qos_depth", 100);
    report_period_sec_ = declare_parameter<double>("report_period_sec", 2.0);

    collision_enable_ = declare_parameter<bool>("collision.enable", true);
    collision_debounce_ = declare_parameter<int>("collision.debounce_count", 3);

    static_relations_ = declare_parameter<std::vector<std::string>>(
      "static_tf.relations", std::vector<std::string>{});
    static_detect_change_ = declare_parameter<bool>("static_tf.detect_value_change", true);
    static_debounce_ = declare_parameter<int>("static_tf.debounce_count", 2);
    for (const auto & r : static_relations_) {relations_set_.insert(r);}

    hz_margin_ = declare_parameter<double>("dynamic_tf.hz_margin", 10.0);
    delay_margin_ms_ = declare_parameter<double>("dynamic_tf.delay_margin_ms", 20.0);
    dynamic_debounce_ = declare_parameter<int>("dynamic_tf.debounce_count", 3);
    // 추적 대상 edge 한정(운영 권장). 비우면 전체 동적 tf 추적(하위호환).
    // 일시적 tf(도킹 등 BT 생성)를 오탐으로 남기지 않으려면 상시 tf만 여기 명시.
    tracked_edges_ = declare_parameter<std::vector<std::string>>(
      "dynamic_tf.tracked_edges", std::vector<std::string>{});
    for (const auto & e : tracked_edges_) {tracked_set_.insert(e);}

    warmup_sec_ = declare_parameter<double>("baseline.warmup_sec", 10.0);
    freeze_after_warmup_ = declare_parameter<bool>("baseline.freeze_after_warmup", true);

    offset_correction_ = declare_parameter<bool>("clock.offset_correction", true);
    history_capacity_ = static_cast<size_t>(declare_parameter<int>("history.capacity", 256));
    stream_expiry_sec_ = declare_parameter<double>("stream_expiry_sec", 60.0);
    // (A) RMW 이식성: /tf reliability 파라미터화. best_effort로 tf를 내보내는 셋업 대응.
    // 기본 reliable(tf2 관례). 구독 reliability는 발행자와 호환돼야 데이터를 받는다.
    tf_reliability_ = declare_parameter<std::string>("tf_reliability", "reliable");

    debug_ = declare_parameter<bool>("debug", false);
    telemetry_edges_ = declare_parameter<std::vector<std::string>>(
      "telemetry_edges", std::vector<std::string>{});
    diagnostics_ = declare_parameter<bool>("diagnostics", true);
    hw_id_ = declare_parameter<std::string>("diagnostics_hardware_id", "");

    buffer_active_ = !static_relations_.empty();  // static 관계 없으면 버퍼 적재 생략(리소스)

    auto tf_qos = rclcpp::QoS(rclcpp::KeepLast(static_cast<size_t>(depth)));
    tf_qos.durability_volatile();
    if (tf_reliability_ == "best_effort") {tf_qos.best_effort();} else {tf_qos.reliable();}
    auto static_qos = rclcpp::QoS(rclcpp::KeepLast(static_cast<size_t>(depth)))
      .reliable().transient_local();  // static은 latched 필요 → transient_local reliable 고정
    auto latched = rclcpp::QoS(1).reliable().transient_local();

    sub_tf_ = create_subscription<tf2_msgs::msg::TFMessage>(
      tf_topic_, tf_qos,
      [this](const tf2_msgs::msg::TFMessage & m, const rclcpp::MessageInfo & i) {
        this->on_tf(m, i, false);
      });
    sub_static_ = create_subscription<tf2_msgs::msg::TFMessage>(
      tf_static_topic_, static_qos,
      [this](const tf2_msgs::msg::TFMessage & m, const rclcpp::MessageInfo & i) {
        this->on_tf(m, i, true);
      });

    pub_collision_ = create_publisher<M::TfProblemSet>("~/tf_collision", latched);
    pub_static_ = create_publisher<M::TfProblemSet>("~/static_tf", latched);
    pub_dynamic_ = create_publisher<M::TfProblemSet>("~/dynamic_tf", latched);
    if (debug_) {
      pub_telemetry_ = create_publisher<M::TfTelemetry>("~/telemetry", rclcpp::QoS(10));
    }
    if (diagnostics_) {
      pub_diag_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
        "/diagnostics", rclcpp::QoS(10));
    }

    srv_history_ = create_service<w_tf_monitor_msgs::srv::GetProblemHistory>(
      "~/get_problem_history",
      [this](
        const std::shared_ptr<w_tf_monitor_msgs::srv::GetProblemHistory::Request> req,
        std::shared_ptr<w_tf_monitor_msgs::srv::GetProblemHistory::Response> res) {
        this->on_history(req, res);
      });

    using namespace std::chrono_literals;
    gid_timer_ = create_wall_timer(1s, [this]() {this->refresh_gid();});
    const auto period = std::chrono::duration<double>(report_period_sec_);
    report_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      [this]() {this->report();});

    node_start_ns_ = clock_.now().nanoseconds();
    last_report_ns_ = node_start_ns_;
    RCLCPP_INFO(
      get_logger(),
      "tf_problem_monitor 시작: period=%.1fs warmup=%.1fs hz_margin=%.1f delay_margin=%.1fms "
      "static_relations=%zu tracked_edges=%zu buffer=%s debug=%s",
      report_period_sec_, warmup_sec_, hz_margin_, delay_margin_ms_,
      static_relations_.size(), tracked_edges_.size(),
      buffer_active_ ? "on" : "off", debug_ ? "on" : "off");
  }

private:
  // ───────────────────────── 수신 콜백 ─────────────────────────
  void refresh_gid()
  {
    for (const auto & ep : get_publishers_info_by_topic(tf_topic_)) {
      const auto & g = ep.endpoint_gid();
      static const char * h = "0123456789abcdef";
      std::string s(2 * g.size(), '0');
      for (size_t i = 0; i < g.size(); ++i) {
        s[2 * i] = h[(g[i] >> 4) & 0xF]; s[2 * i + 1] = h[g[i] & 0xF];
      }
      gid_node_[s] = (ep.node_namespace() == "/")
        ? ep.node_name() : ep.node_namespace() + "/" + ep.node_name();
    }
  }

  void on_tf(
    const tf2_msgs::msg::TFMessage & msg, const rclcpp::MessageInfo & info, bool is_static)
  {
    const int64_t t3 = clock_.now().nanoseconds();
    const auto & ri = info.get_rmw_message_info();
    const int64_t t1 = ri.source_timestamp;
    const int64_t t2 = ri.received_timestamp;
    const std::string gid = gid_hex(ri.publisher_gid);
    const bool latched_backlog = (t1 > 0 && t1 < node_start_ns_);

    // (B) RMW 이식성: source/received timestamp 지원 여부 감지.
    // 값이 오면 지연 지표(transport/delay) 사용 가능 → 표식. 미지원 RMW는 0이라 자동 비활성.
    if (t1 > 0 && t2 > 0) {latency_available_ = true;}

    // 오프셋 추정용: 최소 (t2 - t1) 추적 (표시 보정 전용)
    if (!latched_backlog && t1 > 0 && t2 > 0) {
      const double raw_tr_ms = (t2 - t1) / 1e6;
      if (!offset_seen_ || raw_tr_ms < offset_min_tr_ms_) {
        offset_min_tr_ms_ = raw_tr_ms; offset_seen_ = true;
      }
    }

    std::string node_name = "(unknown)";
    if (auto it = gid_node_.find(gid); it != gid_node_.end()) {node_name = it->second;}

    for (const auto & tf : msg.transforms) {
      const std::string edge = tf.header.frame_id + "->" + tf.child_frame_id;
      const std::string key = gid + "|" + edge;
      const int64_t t0 = rclcpp::Time(tf.header.stamp).nanoseconds();

      auto it = streams_.find(key);
      if (it == streams_.end()) {
        it = streams_.emplace(key, StreamStat{}).first;
        it->second.gid = gid;
        it->second.edge = edge;
        it->second.first_seen_ns = t3;
      }
      auto & s = it->second;
      s.node = node_name;
      s.is_static = is_static;
      s.last_seen_ns = t3;
      ++s.count_period;

      // 레이어 분해 (latched 백로그·static은 지연통계 오염원 → 제외)
      if (!latched_backlog && !is_static && t0 > 0 && t1 > 0 && t2 > 0) {
        const double pub_ms = (t1 - t0) / 1e6;
        const double tr_ms = (t2 - t1) / 1e6;
        const double exec_ms = (t3 - t2) / 1e6;
        const double total_ms = (t3 - t0) / 1e6;
        const double delay_ms = pub_ms + tr_ms;  // = t2 - t0
        s.pub_max = std::max(s.pub_max, pub_ms);
        s.tr_max = std::max(s.tr_max, tr_ms);
        s.exec_max = std::max(s.exec_max, exec_ms);
        s.total_max = std::max(s.total_max, total_ms);
        s.delay_max = std::max(s.delay_max, delay_ms);
        if (!s.learned) {
          s.warmup_delay_sum += delay_ms; ++s.warmup_delay_n;
        }
      }
      if (!s.learned && !is_static) {++s.warmup_count;}

      // 공급자 추적 (a: liveness 기반 LOST/MISSING) — 직접 static edge → 발행 GID
      if (is_static) {edge_provider_gids_[edge].insert(gid);}

      // static 값 추적 (LOST 판정용 버퍼 적재 + CHANGED 비교)
      if (is_static && buffer_active_) {
        const auto & tr = tf.transform;
        const bool finite =
          std::isfinite(tr.translation.x) && std::isfinite(tr.translation.y) &&
          std::isfinite(tr.translation.z) && std::isfinite(tr.rotation.x) &&
          std::isfinite(tr.rotation.y) && std::isfinite(tr.rotation.z) &&
          std::isfinite(tr.rotation.w);
        if (finite) {
          try {
            buffer_.setTransform(tf, node_name.empty() ? gid : node_name, true);
          } catch (const tf2::TransformException &) {}
          check_static_change(edge, tf.transform, node_name);
        }
      }
    }

    // 동적 tf도 버퍼에 넣어야 다홉 static 관계 lookup 가능 (관계 설정 시에만)
    if (!is_static && buffer_active_ && !latched_backlog) {
      for (const auto & tf : msg.transforms) {
        const auto & tr = tf.transform;
        if (std::isfinite(tr.translation.x) && std::isfinite(tr.rotation.w)) {
          try {buffer_.setTransform(tf, gid, false);} catch (const tf2::TransformException &) {}
        }
      }
    }
  }

  // static 불변값이 바뀌었는지 (CHANGED) — 직접 static edge 한정
  void check_static_change(
    const std::string & edge, const geometry_msgs::msg::Transform & tr,
    const std::string & node)
  {
    if (!static_detect_change_) {return;}
    auto it = static_vals_.find(edge);
    if (it == static_vals_.end()) {
      static_vals_[edge] = tr; return;
    }
    const auto & o = it->second;
    const double eps = 1e-6;
    const bool changed =
      std::abs(o.translation.x - tr.translation.x) > eps ||
      std::abs(o.translation.y - tr.translation.y) > eps ||
      std::abs(o.translation.z - tr.translation.z) > eps ||
      std::abs(o.rotation.x - tr.rotation.x) > eps ||
      std::abs(o.rotation.y - tr.rotation.y) > eps ||
      std::abs(o.rotation.z - tr.rotation.z) > eps ||
      std::abs(o.rotation.w - tr.rotation.w) > eps;
    if (changed && relations_set_.count(edge)) {
      pending_static_changed_[edge] = node;  // report()에서 후보로 소비
    }
    it->second = tr;
  }

  // ───────────────────────── 주기 평가 ─────────────────────────
  void report()
  {
    const int64_t now_ns = clock_.now().nanoseconds();
    double elapsed = (now_ns - last_report_ns_) / 1e9;
    if (elapsed <= 0.0) {elapsed = report_period_sec_;}
    last_report_ns_ = now_ns;

    // (B) 워밍업 지났는데도 타임스탬프가 안 오면 1회 안내 — 지연 지표만 비활성, 나머지는 정상
    const bool warmed_up = (now_ns - node_start_ns_) >= static_cast<int64_t>(warmup_sec_ * 1e9);
    if (warmed_up && !latency_available_ && !latency_warned_) {
      latency_warned_ = true;
      RCLCPP_WARN(
        get_logger(),
        "이 RMW는 source/received timestamp를 제공하지 않습니다 → transport/delay 지표 비활성. "
        "rate/collision/static 판정은 정상 동작합니다.");
    }

    // 이번 주기 후보 (key = type|id)
    std::unordered_map<std::string, Problem> cand;

    detect_dynamic(now_ns, elapsed, cand);
    if (collision_enable_) {detect_collision(now_ns, cand);}
    detect_static(now_ns, cand);

    reconcile(now_ns, cand);

    publish_set(pub_collision_, Cat::Collision, now_ns);
    publish_set(pub_static_, Cat::Static, now_ns);
    publish_set(pub_dynamic_, Cat::Dynamic, now_ns);

    if (debug_ && pub_telemetry_) {publish_telemetry(now_ns, elapsed);}
    if (diagnostics_ && pub_diag_) {publish_diagnostics(now_ns, elapsed);}

    // 주기 누적 리셋 + churn 만료
    const int64_t expiry_ns = static_cast<int64_t>(stream_expiry_sec_ * 1e9);
    for (auto it = streams_.begin(); it != streams_.end();) {
      auto & s = it->second;
      s.count_period = 0;
      s.pub_max = s.tr_max = s.exec_max = s.total_max = s.delay_max = 0.0;
      // 추적 대상(명시된 edge)은 만료하지 않는다 → 죽어도 스트림 유지해 알람 지속.
      // (비추적/all-mode 스트림만 churn 방지 위해 만료)
      const bool is_tracked = tracked_set_.count(s.edge) > 0;
      if (!is_tracked && now_ns - s.last_seen_ns > expiry_ns) {
        it = streams_.erase(it);
      } else {
        ++it;
      }
    }
    pending_static_changed_.clear();
  }

  void detect_dynamic(
    int64_t now_ns, double elapsed, std::unordered_map<std::string, Problem> & cand)
  {
    const int64_t warmup_ns = static_cast<int64_t>(warmup_sec_ * 1e9);
    for (auto & [key, s] : streams_) {
      if (s.is_static) {continue;}
      // 추적 대상 한정: 목록 지정 시 그 edge만(일시적 tf 오탐 방지). 비면 전체.
      if (!tracked_set_.empty() && !tracked_set_.count(s.edge)) {continue;}

      // 워밍업 종료 시 nominal 고정
      if (!s.learned && (now_ns - s.first_seen_ns) >= warmup_ns) {
        const double age = std::max(1e-3, (now_ns - s.first_seen_ns) / 1e9);
        s.nominal_hz = s.warmup_count / age;
        s.nominal_delay_ms = (s.warmup_delay_n > 0)
          ? s.warmup_delay_sum / s.warmup_delay_n : 0.0;
        s.learned = freeze_after_warmup_ ? true : s.learned;
      }
      if (!s.learned) {continue;}  // 학습 중엔 판정 보류

      const double cur_hz = s.count_period / elapsed;
      const bool tracked_mode = !tracked_set_.empty();
      // 추적 대상이 완전히 끊기면(0건) 마진과 무관하게 알람 — "안 들어오면 그게 문제".
      // (저율 tf는 nominal<margin이라 마진 비교만으론 0Hz여도 안 걸리는 허점 방지)
      const bool stopped = (tracked_mode && s.count_period == 0);
      // RATE: 발행 중단 또는 nominal 에서 hz_margin 이상 하락
      if (stopped || (s.nominal_hz > 0.0 && cur_hz < (s.nominal_hz - hz_margin_))) {
        Problem p = make_dynamic(s, Problem::TYPE_DYNAMIC_RATE, cur_hz);
        char buf[160];
        if (stopped) {
          p.severity = Problem::SEV_ERROR;  // 추적 critical tf의 완전 중단 = ERROR
          std::snprintf(
            buf, sizeof(buf), "발행 중단(0Hz), 추적 대상 (nominal %.1fHz)", s.nominal_hz);
        } else {
          std::snprintf(
            buf, sizeof(buf), "rate %.1fHz < nominal %.1f - margin %.1f",
            cur_hz, s.nominal_hz, hz_margin_);
        }
        p.detail = buf;
        cand[std::to_string(p.type) + "|" + p.id] = p;
      }
      // DELAY: 주기 max delay 가 nominal+margin 초과 (표본 있을 때만)
      if (s.count_period > 0 && s.delay_max > (s.nominal_delay_ms + delay_margin_ms_)) {
        Problem p = make_dynamic(s, Problem::TYPE_DYNAMIC_DELAY, cur_hz);
        char buf[160];
        std::snprintf(
          buf, sizeof(buf), "max delay %.2fms > nominal %.2f + margin %.1f (transport_max %.2f)",
          s.delay_max, s.nominal_delay_ms, delay_margin_ms_, disp(s.tr_max));
        p.detail = buf;
        cand[std::to_string(p.type) + "|" + p.id] = p;
      }
    }
  }

  Problem make_dynamic(const StreamStat & s, uint8_t type, double /*cur_hz*/)
  {
    Problem p;
    p.id = s.edge;
    p.type = type;
    p.severity = Problem::SEV_WARN;
    p.edge = s.edge;
    p.nodes = {s.node};
    // pub_pipeline(t1-t0)은 발행자 단일 시계라 오프셋 무관 → 보정 안 함.
    // transport(t2-t1)만 보정, 샘플이 있을 때만(무트래픽 시 가짜값 방지).
    p.pub_pipeline_max_ms = s.pub_max;
    p.transport_max_ms = (s.tr_max > 0.0) ? disp(s.tr_max) : 0.0;
    p.exec_max_ms = s.exec_max;  // 모니터 기준(보정 안 함)
    p.total_max_ms = s.total_max;
    p.measured_delay_ms = s.delay_max;
    p.nominal_hz = s.nominal_hz;
    p.nominal_delay_ms = s.nominal_delay_ms;
    return p;
  }

  void detect_collision(int64_t /*now_ns*/, std::unordered_map<std::string, Problem> & cand)
  {
    // edge → 이번 주기 활성 (gid,node) 모음
    // 노드명 기준 그룹화: 같은 노드가 여러 GID(publisher)로 내도 충돌 아님.
    // 서로 "다른 노드"가 같은 edge를 낼 때만 권한 충돌. (노드명 미해결 시 gid를 정체성으로)
    std::unordered_map<std::string, std::map<std::string, std::string>> by_edge;  // edge→{id→표시}
    for (auto & [key, s] : streams_) {
      if (s.count_period == 0) {continue;}
      const bool known = (!s.node.empty() && s.node != "(unknown)");
      // 노드명을 알면 그것을 정체성·표시로(짧은 GID는 RMW에 따라 비변별적이라 혼란).
      // 미해결이면 gid로 구분.
      const std::string identity = known ? s.node : ("gid:" + s.gid.substr(0, 8));
      by_edge[s.edge][identity] = identity;
    }
    for (auto & [edge, authorities] : by_edge) {
      if (authorities.size() < 2) {continue;}  // 서로 다른 발행 주체 2개 이상 = 충돌
      Problem p;
      p.id = edge;
      p.type = Problem::TYPE_COLLISION;
      p.severity = Problem::SEV_ERROR;
      p.edge = edge;
      for (auto & [id, disp] : authorities) {p.nodes.push_back(disp);}
      p.detail = std::to_string(authorities.size()) + "개 노드가 동일 edge 발행";
      cand[std::to_string(p.type) + "|" + p.id] = p;
    }
  }

  void detect_static(int64_t now_ns, std::unordered_map<std::string, Problem> & cand)
  {
    // 현재 살아있는 /tf_static 발행자 GID 집합 (그래프 조회)
    std::unordered_set<std::string> live;
    for (const auto & ep : get_publishers_info_by_topic(tf_static_topic_)) {
      const auto & g = ep.endpoint_gid();
      static const char * h = "0123456789abcdef";
      std::string s(2 * g.size(), '0');
      for (size_t i = 0; i < g.size(); ++i) {
        s[2 * i] = h[(g[i] >> 4) & 0xF]; s[2 * i + 1] = h[g[i] & 0xF];
      }
      live.insert(s);
    }
    const bool warmed = (now_ns - node_start_ns_) >= static_cast<int64_t>(warmup_sec_ * 1e9);

    for (const auto & rel : static_relations_) {
      const auto pos = rel.find("->");
      if (pos == std::string::npos) {continue;}
      const std::string parent = rel.substr(0, pos);
      const std::string child = rel.substr(pos + 2);

      auto pit = edge_provider_gids_.find(rel);
      const bool has_provider = (pit != edge_provider_gids_.end() && !pit->second.empty());

      if (has_provider) {
        // (a) 직접 static edge: 공급자 GID 중 살아있는 게 하나라도 있나
        bool any_live = false;
        for (const auto & g : pit->second) {if (live.count(g)) {any_live = true; break;}}
        // (경량 C) 매칭 신뢰: 공급자 GID가 그래프 live 집합에 잡힌 적이 있으면
        // 이 RMW에서 msg-info GID ↔ 그래프 GID 매칭이 동작함을 확인 → liveness LOST 신뢰.
        if (any_live) {gid_liveness_trusted_ = true; continue;}     // 살아있음 = OK
        if (gid_liveness_trusted_) {                                // 신뢰됨 → 진짜 전멸 = LOST
          Problem p;
          p.id = rel; p.type = Problem::TYPE_STATIC_LOST; p.severity = Problem::SEV_ERROR;
          p.edge = rel;
          p.detail = "static 공급자 전멸(새 노드는 이 관계를 못 받음)";
          cand[std::to_string(p.type) + "|" + p.id] = p;
          continue;
        }
        // GID 매칭이 이 RMW에서 검증 안 됨 → liveness LOST 오탐 방지, 아래 canTransform 폴백으로.
        if (!gid_untrust_warned_) {
          gid_untrust_warned_ = true;
          RCLCPP_WARN(
            get_logger(),
            "이 RMW에서 발행자 GID 매칭이 확인되지 않아 static LOST(liveness)를 보류하고 "
            "canTransform 폴백을 씁니다(오탐 방지).");
        }
        // fall through to fallback below
      }

      // 직접 공급자 없음 → 다홉(chain)일 수 있으니 버퍼 canTransform 폴백.
      // 프레임 미존재 시 canTransform이 매 주기 WARN을 뱉으므로 존재 확인 후 호출.
      bool ok = false;
      if (buffer_active_ && buffer_._frameExists(parent) && buffer_._frameExists(child)) {
        ok = buffer_.canTransform(parent, child, tf2::TimePointZero);
      }
      if (ok) {ever_ok_.insert(rel); continue;}
      if (ever_ok_.count(rel)) {  // 체인으로 조회되던게 끊김 → LOST
        Problem p;
        p.id = rel; p.type = Problem::TYPE_STATIC_LOST; p.severity = Problem::SEV_ERROR;
        p.edge = rel; p.detail = "이전엔 조회되던 static 관계가 조회 불가(체인 끊김)";
        cand[std::to_string(p.type) + "|" + p.id] = p;
      } else if (warmed) {  // 한 번도 성립 못함(공급자도 체인도 없음) → MISSING
        Problem p;
        p.id = rel; p.type = Problem::TYPE_STATIC_MISSING; p.severity = Problem::SEV_ERROR;
        p.edge = rel; p.detail = "config 지정 static 관계가 한 번도 공급/조회되지 않음(오설정·노드 미기동)";
        cand[std::to_string(p.type) + "|" + p.id] = p;
      }
    }
    // CHANGED: 이번 주기에 감지된 값 변경 (이벤트성 → 다음 주기에 자동 해제)
    for (auto & [edge, node] : pending_static_changed_) {
      Problem p;
      p.id = edge; p.type = Problem::TYPE_STATIC_CHANGED; p.severity = Problem::SEV_WARN;
      p.edge = edge; p.nodes = {node};
      p.detail = "불변이어야 할 static 값이 런타임에 변경됨";
      cand[std::to_string(p.type) + "|" + p.id] = p;
    }
  }

  int debounce_for(uint8_t type) const
  {
    switch (type) {
      case Problem::TYPE_COLLISION: return std::max(1, collision_debounce_);
      case Problem::TYPE_DYNAMIC_RATE:
      case Problem::TYPE_DYNAMIC_DELAY: return std::max(1, dynamic_debounce_);
      case Problem::TYPE_STATIC_CHANGED: return 1;  // 이벤트성 → 즉시 반영
      // LOST/MISSING: 디스커버리 지연·재시작 공백 흡수
      case Problem::TYPE_STATIC_LOST:
      case Problem::TYPE_STATIC_MISSING: return std::max(1, static_debounce_);
    }
    return 1;
  }

  // 후보 ↔ 레지스트리 조정 (디바운스 + 활성/해제 전이)
  void reconcile(int64_t now_ns, std::unordered_map<std::string, Problem> & cand)
  {
    builtin_interfaces::msg::Time now_t = rclcpp::Time(now_ns);

    std::unordered_set<std::string> seen;
    for (auto & [k, tp] : cand) {
      seen.insert(k);
      auto & rec = reg_[k];
      const bool fresh = rec.p.id.empty() && rec.p.edge.empty();
      // 동적 데이터 갱신 (관리 필드 제외)
      const uint32_t occ = rec.p.occurrence_count;
      const bool was_active = rec.p.active;
      const auto first = rec.p.first_seen;
      rec.p = tp;
      rec.p.occurrence_count = occ;
      rec.p.active = was_active;
      rec.p.first_seen = first;
      if (fresh) {rec.p.first_seen = now_t;}
      rec.p.last_seen = now_t;

      rec.bad++; rec.good = 0;
      if (!rec.p.active && static_cast<int>(rec.bad) >= debounce_for(rec.p.type)) {
        rec.p.active = true;
        rec.p.first_seen = now_t;
        rec.p.occurrence_count++;
        total_[cat_of(rec.p.type)]++;
      }
    }
    for (auto & [k, rec] : reg_) {
      if (seen.count(k)) {continue;}
      rec.good++; rec.bad = 0;
      if (rec.p.active && static_cast<int>(rec.good) >= debounce_for(rec.p.type)) {
        rec.p.active = false;
        push_history(rec.p);
      }
    }
  }

  void push_history(const Problem & p)
  {
    if (history_.size() >= history_capacity_) {
      history_.pop_front(); ++dropped_count_;
    }
    history_.push_back(p);
  }

  void publish_set(
    rclcpp::Publisher<M::TfProblemSet>::SharedPtr & pub, Cat c, int64_t now_ns)
  {
    M::TfProblemSet set;
    set.header.stamp = rclcpp::Time(now_ns);
    for (auto & [k, rec] : reg_) {
      if (rec.p.active && cat_of(rec.p.type) == c) {set.problems.push_back(rec.p);}
    }
    set.current_count = static_cast<uint32_t>(set.problems.size());
    set.total_count = total_[c];
    pub->publish(set);
  }

  // ───────────────────────── 텔레메트리(debug) ─────────────────────────
  // edge에 해당하는 스트림: 이번 주기 수신 많은 것 우선, 없으면 학습된 것
  const StreamStat * find_stream_for_edge(const std::string & edge) const
  {
    const StreamStat * best = nullptr;
    for (const auto & [k, s] : streams_) {
      if (s.is_static || s.edge != edge) {continue;}
      if (!best ||
        s.count_period > best->count_period ||
        (best->count_period == 0 && s.learned && !best->learned))
      {
        best = &s;
      }
    }
    return best;
  }

  void publish_telemetry(int64_t now_ns, double elapsed)
  {
    // 슬롯 목록: config 지정 시 그 순서 고정, 아니면 all-mode 슬롯 예약(append-only)
    std::vector<std::string> * slots;
    if (!telemetry_edges_.empty()) {
      slots = &telemetry_edges_;
    } else {
      for (const auto & [k, s] : streams_) {
        if (s.is_static) {continue;}
        if (std::find(telemetry_slots_.begin(), telemetry_slots_.end(), s.edge) ==
          telemetry_slots_.end())
        {
          telemetry_slots_.push_back(s.edge);
        }
      }
      slots = &telemetry_slots_;
    }

    M::TfTelemetry msg;
    msg.header.stamp = rclcpp::Time(now_ns);
    double min_hzh = std::numeric_limits<double>::infinity();
    double min_dh = std::numeric_limits<double>::infinity();
    double worst_crit = std::numeric_limits<double>::infinity();
    std::string worst;
    uint32_t present_n = 0;

    for (const auto & edge : *slots) {
      M::TfStreamTelemetry t;
      t.edge = edge;
      const StreamStat * s = find_stream_for_edge(edge);
      if (s) {
        t.publisher_node = s->node;
        t.present = (s->count_period > 0);
        t.learned = s->learned;
        t.current_hz = s->count_period / elapsed;
        t.current_delay_ms = s->delay_max;
        t.pub_pipeline_max_ms = s->pub_max;
        t.transport_max_ms = (s->tr_max > 0.0) ? disp(s->tr_max) : 0.0;
        t.exec_max_ms = s->exec_max;
        t.nominal_hz = s->nominal_hz;
        t.nominal_delay_ms = s->nominal_delay_ms;
        t.count = s->count_period;
        if (s->learned) {
          t.hz_headroom = t.current_hz - (s->nominal_hz - hz_margin_);
          const double cur_delay = (s->count_period > 0) ? s->delay_max : 0.0;
          t.delay_headroom_ms = (s->nominal_delay_ms + delay_margin_ms_) - cur_delay;
          min_hzh = std::min(min_hzh, t.hz_headroom);
          min_dh = std::min(min_dh, t.delay_headroom_ms);
          // hz/delay를 마진 대비 정규화(남은 비율)해 통합 비교 → 진짜 최악 edge
          const double hf = t.hz_headroom / std::max(1e-9, hz_margin_);
          const double df = t.delay_headroom_ms / std::max(1e-9, delay_margin_ms_);
          const double crit = std::min(hf, df);
          if (crit < worst_crit) {worst_crit = crit; worst = edge;}
        }
        if (t.present) {++present_n;}
      } else {
        t.present = false; t.learned = false;  // 슬롯만 존재(아직/전혀 미발행)
      }
      msg.streams.push_back(t);
    }
    msg.min_hz_headroom = std::isinf(min_hzh) ? 0.0 : min_hzh;
    msg.min_delay_headroom_ms = std::isinf(min_dh) ? 0.0 : min_dh;
    msg.worst_edge = worst;
    msg.num_streams = present_n;
    pub_telemetry_->publish(msg);
  }

  // ───────────────────────── diagnostics ─────────────────────────
  static std::string fmt(double v)
  {
    char b[32]; std::snprintf(b, sizeof(b), "%.3f", v); return b;
  }
  static diagnostic_msgs::msg::KeyValue kv(const std::string & k, const std::string & v)
  {
    diagnostic_msgs::msg::KeyValue x; x.key = k; x.value = v; return x;
  }
  static uint8_t sev_to_level(uint8_t sev)
  {
    using DS = diagnostic_msgs::msg::DiagnosticStatus;
    return (sev == Problem::SEV_ERROR) ? DS::ERROR : DS::WARN;
  }

  void publish_diagnostics(int64_t now_ns, double elapsed)
  {
    using DS = diagnostic_msgs::msg::DiagnosticStatus;
    diagnostic_msgs::msg::DiagnosticArray arr;
    arr.header.stamp = rclcpp::Time(now_ns);
    const std::string P = "tf_monitor";

    // 카테고리 롤업: 활성 문제의 최악 레벨 + 개수
    struct Roll {uint8_t lvl {DS::OK}; uint32_t active {0};};
    std::unordered_map<int, Roll> roll;
    for (const auto & [k, rec] : reg_) {
      if (!rec.p.active) {continue;}
      auto & r = roll[static_cast<int>(cat_of(rec.p.type))];
      r.active++;
      r.lvl = std::max(r.lvl, sev_to_level(rec.p.severity));
    }
    auto make_cat = [&](Cat c, const char * label) {
      DS s; s.name = P + ": " + label; s.hardware_id = hw_id_;
      const auto it = roll.find(static_cast<int>(c));
      const uint32_t active = (it != roll.end()) ? it->second.active : 0;
      s.level = (it != roll.end()) ? it->second.lvl : DS::OK;
      s.message = active ? (std::to_string(active) + " active") : "OK";
      s.values.push_back(kv("active", std::to_string(active)));
      s.values.push_back(kv("total", std::to_string(total_[c])));
      arr.status.push_back(s);
    };
    make_cat(Cat::Collision, "Collision");
    make_cat(Cat::Static, "Static");
    make_cat(Cat::Dynamic, "Dynamic");

    // tracked edge별 고정 행
    for (const auto & edge : tracked_edges_) {
      DS s; s.name = P + ": " + edge; s.hardware_id = hw_id_;
      uint8_t lvl = DS::OK; std::string msg = "OK";
      for (const auto & [k, rec] : reg_) {
        if (rec.p.active && rec.p.edge == edge && cat_of(rec.p.type) == Cat::Dynamic) {
          const uint8_t l = sev_to_level(rec.p.severity);
          if (l >= lvl) {lvl = l; msg = rec.p.detail;}
        }
      }
      s.level = lvl;
      const StreamStat * st = find_stream_for_edge(edge);
      if (st) {
        const double hz = st->count_period / elapsed;
        if (lvl == DS::OK) {char b[48]; std::snprintf(b, sizeof(b), "%.1f Hz", hz); msg = b;}
        s.values.push_back(kv("current_hz", fmt(hz)));
        s.values.push_back(kv("nominal_hz", fmt(st->nominal_hz)));
        s.values.push_back(kv("delay_max_ms", fmt(st->delay_max)));
        s.values.push_back(kv("present", st->count_period > 0 ? "true" : "false"));
        s.values.push_back(kv("learned", st->learned ? "true" : "false"));
      } else {
        if (lvl == DS::OK) {msg = "no stream yet";}
        s.values.push_back(kv("present", "false"));
      }
      s.message = msg;
      arr.status.push_back(s);
    }

    // Self 하트비트: 갱신 끊기면 aggregator가 STALE → 모니터 사망 감지
    {
      DS s; s.name = P + ": Self"; s.hardware_id = hw_id_;
      s.level = DS::OK; s.message = "alive";
      s.values.push_back(kv("uptime_sec", fmt((now_ns - node_start_ns_) / 1e9)));
      s.values.push_back(kv("streams", std::to_string(streams_.size())));
      s.values.push_back(kv("report_period_sec", fmt(report_period_sec_)));
      s.values.push_back(kv("latency_available", latency_available_ ? "true" : "false"));
      s.values.push_back(kv("static_liveness_trusted", gid_liveness_trusted_ ? "true" : "false"));
      arr.status.push_back(s);
    }

    pub_diag_->publish(arr);
  }

  // ───────────────────────── 서비스 ─────────────────────────
  void on_history(
    const std::shared_ptr<w_tf_monitor_msgs::srv::GetProblemHistory::Request> req,
    std::shared_ptr<w_tf_monitor_msgs::srv::GetProblemHistory::Response> res)
  {
    auto match = [&](const Problem & p) {
      if (req->type_filter != w_tf_monitor_msgs::srv::GetProblemHistory::Request::TYPE_ANY &&
        p.type != req->type_filter) {return false;}
      if (!req->edge_filter.empty() && p.edge != req->edge_filter) {return false;}
      return true;
    };
    for (const auto & p : history_) {if (match(p)) {res->history.push_back(p);}}
    for (auto & [k, rec] : reg_) {  // 현재 활성도 포함
      if (rec.p.active && match(rec.p)) {res->history.push_back(rec.p);}
    }
    uint32_t total = 0;
    for (auto & [c, n] : total_) {total += n;}
    res->total_count = total;
    res->dropped_count = dropped_count_;
  }

  // 표시 보정값 (음수 transport 방지): 판정엔 안 쓰고 표시에만
  double disp(double tr_ms) const
  {
    if (!offset_correction_ || !offset_seen_) {return tr_ms;}
    const double v = tr_ms - offset_min_tr_ms_;
    return v < 0.0 ? 0.0 : v;
  }

  // 파라미터
  std::string tf_topic_, tf_static_topic_;
  double report_period_sec_ {2.0};
  bool collision_enable_ {true};
  int collision_debounce_ {3};
  std::vector<std::string> static_relations_;
  bool static_detect_change_ {true};
  int static_debounce_ {2};
  double hz_margin_ {10.0}, delay_margin_ms_ {20.0};
  int dynamic_debounce_ {3};
  std::vector<std::string> tracked_edges_;
  std::unordered_set<std::string> tracked_set_;
  double warmup_sec_ {10.0};
  bool freeze_after_warmup_ {true};
  bool offset_correction_ {true};
  size_t history_capacity_ {256};
  double stream_expiry_sec_ {60.0};
  bool buffer_active_ {false};
  bool debug_ {false};
  std::vector<std::string> telemetry_edges_;
  std::vector<std::string> telemetry_slots_;
  bool diagnostics_ {true};
  std::string hw_id_;
  std::string tf_reliability_ {"reliable"};

  // RMW 이식성 상태 플래그
  bool latency_available_ {false};   // (B) source/received timestamp 수신 여부
  bool latency_warned_ {false};
  bool gid_liveness_trusted_ {false}; // (C) msg-info GID ↔ 그래프 GID 매칭 확인됨
  bool gid_untrust_warned_ {false};

  rclcpp::Clock clock_ {RCL_SYSTEM_TIME};
  int64_t node_start_ns_ {0};
  int64_t last_report_ns_ {0};

  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr sub_tf_, sub_static_;
  rclcpp::Publisher<M::TfProblemSet>::SharedPtr pub_collision_, pub_static_, pub_dynamic_;
  rclcpp::Publisher<M::TfTelemetry>::SharedPtr pub_telemetry_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr pub_diag_;
  rclcpp::Service<w_tf_monitor_msgs::srv::GetProblemHistory>::SharedPtr srv_history_;
  rclcpp::TimerBase::SharedPtr gid_timer_, report_timer_;

  tf2::BufferCore buffer_;
  std::unordered_map<std::string, std::string> gid_node_;
  std::unordered_map<std::string, StreamStat> streams_;
  std::unordered_map<std::string, ProblemRec> reg_;
  std::unordered_map<Cat, uint32_t> total_ {
    {Cat::Collision, 0}, {Cat::Static, 0}, {Cat::Dynamic, 0}};
  std::deque<Problem> history_;
  uint32_t dropped_count_ {0};

  // static
  std::unordered_set<std::string> relations_set_ {};
  std::unordered_set<std::string> ever_ok_;
  std::unordered_map<std::string, std::unordered_set<std::string>> edge_provider_gids_;
  std::unordered_map<std::string, geometry_msgs::msg::Transform> static_vals_;
  std::unordered_map<std::string, std::string> pending_static_changed_;

  // offset 표시 보정
  bool offset_seen_ {false};
  double offset_min_tr_ms_ {0.0};
};

}  // namespace tf_monitor

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<tf_monitor::TfProblemMonitor>());
  rclcpp::shutdown();
  return 0;
}
