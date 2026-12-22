#pragma once
// OpenCR 보드 진단 항목 → 화면 줄: 배터리 막대 (3S 전압 기준 %) · 바퀴 온도 · 전류 · 마지막 오류 · 링크 · 가동 시간.
#include <utility>

#include "srf_engine/msgs.hpp"
#include "srf_viz/core/presentation/line.hpp"

namespace opencr_srf::viz {

class OpenCrReport {
 public:
  explicit OpenCrReport(srf_engine::msgs::DiagnosticStatus status) : status_(std::move(status)) {}
  // 첫 줄 = 이름 · 메시지 (수준 색), 그다음 값 줄들
  [[nodiscard]] srf_viz::core::Lines lines() const;

 private:
  srf_engine::msgs::DiagnosticStatus status_;
};

}  // namespace opencr_srf::viz
