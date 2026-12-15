#pragma once

#include <cstdint>
#include <mutex>
#include <string>

#include "srf_engine/msgs.hpp"
#include "srf_engine/net/rpc_codec.hpp"

// buzzer 서비스: OpenCR 부저를 frequency(Hz) 로 duration(ms) 동안 울린다. 서비스는 로봇 앱이 연다.
// header-only — 앱 뷰어(viz/)는 opencr_srf 라이브러리 없이 이 헤더만 쓴다.
namespace opencr_srf {

inline constexpr const char* BUZZER_SERVICE = "buzzer";

struct BuzzerRequest {
  std::int32_t frequency = 2000;
  std::int32_t duration = 150;
};
struct BuzzerResponse {
  bool success = false;
  std::string message;
};

// 피어 네트워크 codec 등록 (여러 번 불러도 한 번만). 서비스를 여는 쪽과 다른 프로세스에서 부르는 쪽 모두 부른다.
inline void register_buzzer_codecs() {
  static std::once_flag once;
  std::call_once(once, [] {
    using srf_engine::net::RpcReader;
    using srf_engine::net::RpcWriter;
    srf_engine::net::register_rpc_codec<BuzzerRequest>(
        "opencr_srf/srv/Buzzer_Request",
        [](RpcWriter& w, const BuzzerRequest& value) {
          w.u32(static_cast<std::uint32_t>(value.frequency));
          w.u32(static_cast<std::uint32_t>(value.duration));
        },
        [](RpcReader& r, BuzzerRequest& value) {
          value.frequency = static_cast<std::int32_t>(r.u32());
          value.duration = static_cast<std::int32_t>(r.u32());
          return true;
        });
    srf_engine::net::register_rpc_codec<BuzzerResponse>(
        "opencr_srf/srv/Buzzer_Response",
        [](RpcWriter& w, const BuzzerResponse& value) {
          w.u8(value.success ? 1U : 0U);
          w.str(value.message);
        },
        [](RpcReader& r, BuzzerResponse& value) {
          value.success = r.u8() != 0;
          value.message = r.str();
          return true;
        });
  });
}

}  // namespace opencr_srf

SRF_MESSAGE_NAME(opencr_srf::BuzzerRequest, "opencr_srf/srv/Buzzer_Request")
SRF_MESSAGE_NAME(opencr_srf::BuzzerResponse, "opencr_srf/srv/Buzzer_Response")
