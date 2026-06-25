// Copyright 2026
// tf_monitor - Phase 1 (Core + T0)
//
// 온라인 통계 엔진: Welford 알고리즘으로 평균/분산을 누적하고,
// 고정 크기 롤링 윈도우로 p50/p95/p99 퍼센타일을 근사 계산한다.
// (TECH_SPEC §4 통계 엔진)

#ifndef TF_MONITOR__RUNNING_STAT_HPP_
#define TF_MONITOR__RUNNING_STAT_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <limits>
#include <vector>

namespace tf_monitor
{

/// 단일 스칼라 시계열에 대한 온라인 통계.
/// - 평균/표준편차(지터): Welford (수치 안정적, 메모리 O(1))
/// - min/max: 누적
/// - 퍼센타일: 최근 window_size개를 보관한 롤링 윈도우에서 nth_element로 근사
class RunningStat
{
public:
  RunningStat() = default;
  explicit RunningStat(std::size_t window_size)
  : window_size_(window_size) {}

  void add(double x)
  {
    // Welford
    ++count_;
    const double delta = x - mean_;
    mean_ += delta / static_cast<double>(count_);
    const double delta2 = x - mean_;
    m2_ += delta * delta2;

    min_ = std::min(min_, x);
    max_ = std::max(max_, x);
    last_ = x;

    window_.push_back(x);
    if (window_.size() > window_size_) {
      window_.pop_front();
    }
  }

  std::size_t count() const {return count_;}
  double mean() const {return count_ > 0 ? mean_ : 0.0;}
  double last() const {return last_;}
  double min() const {return count_ > 0 ? min_ : 0.0;}
  double max() const {return count_ > 0 ? max_ : 0.0;}

  /// 표본 표준편차 (지터). count<2면 0.
  double stddev() const
  {
    if (count_ < 2) {return 0.0;}
    return std::sqrt(m2_ / static_cast<double>(count_ - 1));
  }

  /// 롤링 윈도우 기반 퍼센타일 (0.0~1.0). 윈도우가 비면 0.
  double percentile(double q) const
  {
    if (window_.empty()) {return 0.0;}
    std::vector<double> buf(window_.begin(), window_.end());
    const std::size_t n = buf.size();
    std::size_t idx = static_cast<std::size_t>(q * static_cast<double>(n - 1) + 0.5);
    idx = std::min(idx, n - 1);
    std::nth_element(buf.begin(), buf.begin() + idx, buf.end());
    return buf[idx];
  }

private:
  std::size_t window_size_ {512};
  std::size_t count_ {0};
  double mean_ {0.0};
  double m2_ {0.0};
  double min_ {std::numeric_limits<double>::infinity()};
  double max_ {-std::numeric_limits<double>::infinity()};
  double last_ {0.0};
  std::deque<double> window_;
};

}  // namespace tf_monitor

#endif  // TF_MONITOR__RUNNING_STAT_HPP_
