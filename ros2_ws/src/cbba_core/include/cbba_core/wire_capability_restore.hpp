// CAPABILITY_RESTORE（種類 17，2026-12-12）：值班確認某台的工具修好了，閘道下達「這台的這個能力恢復」，轉送。
// 協定版本 5 不變：沒升級的節點在 parseHeader 就丟掉這種封包（種類超過它認得的），其他照常。
//
// 為什麼：E_HW 回報的故障能力是「故障」狀態（failed_caps），不是拿掉——修好就該恢復。原本只能在那台機器上發
// capability_restored（或重開 cbba_node），值班在地面站做不到。
// 誰送：cancel_authorities 裡的節點（閘道）；收的一端也檢查來源，不是授權的管理端就不套用（照樣轉送，讓別台自己判斷）。
// 錯開送 3 份（0、0.3、1.0 s，每份換新序號）；目標收到同一個能力的恢復，重複套用沒有影響。
//
//   表頭 20 | 轉送區塊 14 | target_id 2 | capability 1 | t_ms 8
//   共 45 B
//
//   target_id   要恢復的是哪一台（1～65534）
//   capability  能力的位元位置（capabilities.hpp 的 Capability，和 tools.yaml 的 bit 一致）；超過已知的當壞封包
//   t_ms        下達的時刻（送出者的系統時鐘 ms；只記錄用）
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "cbba_core/wire_header.hpp"

namespace cbba_core::wire
{

constexpr std::size_t kCapabilityRestoreSize = kHeaderSize + kRelaySize + 11;

struct CapabilityRestoreBody
{
  RelayHeader relay;
  std::uint16_t target_id{0};
  std::uint8_t capability{0};
  std::uint64_t t_ms{0};
};

// 編碼成完整封包。origin_id、target_id 不合法、capability 不認得時丟出 std::invalid_argument
std::vector<std::uint8_t> encodeCapabilityRestore(Header header, const CapabilityRestoreBody & body);

std::optional<CapabilityRestoreBody> decodeCapabilityRestore(const std::uint8_t * data, std::size_t size);
inline std::optional<CapabilityRestoreBody> decodeCapabilityRestore(const std::vector<std::uint8_t> & bytes)
{
  return decodeCapabilityRestore(bytes.data(), bytes.size());
}

}  // namespace cbba_core::wire
