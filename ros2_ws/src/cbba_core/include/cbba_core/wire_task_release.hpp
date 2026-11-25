// TASK_RELEASE（種類 16，2026-11-25）：正式指派為什麼結束（〈CBBA 指派、釋放與事件狀態確認設計〉第 3 節），轉送。
// 協定版本 5 不變：沒升級的節點在 parseHeader 就丟掉這種封包（種類超過它認得的），其他照常。
//
// 誰送：結束自己「保留」或「執行中」指派的節點（被搶占、平板接管、急停、電量、改版、過期、執行失敗），
// 以及替失聯的持有者撤銷鎖定的節點（失聯接手，executor 是失聯的那台、reason LOST_COMMUNICATION）。
// 錯開送 3 份（0、0.3、1.0 s，每份換新序號）；收的一端依 (task_id, executor, assign_version) 合併，結果相同不用去重複。
//
//   表頭 20 | 轉送區塊 14 | task_id 8 | revision 2 | executor 2 | assign_version 8 | reason 1 | t_ms 8
//   共 63 B
//
//   executor        結束的是誰的指派（1～65534）
//   assign_version  結束的那一個正式指派版本（不是結束後的新版本）
//   reason          ReleaseReason（0 UNKNOWN、1 PREEMPTED、2 MANUAL_TAKEOVER、3 EMERGENCY_STOP、4 LOST_COMMUNICATION、
//                   5 BATTERY_LOW、6 REVISION_CHANGED、7 TASK_CANCELLED、8 EXECUTION_FAILED）；更大的當壞封包
//   t_ms            結束的時刻（送出者的系統時鐘 ms，要對時；只記錄用）
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "cbba_core/wire_header.hpp"

namespace cbba_core::wire
{

constexpr std::size_t kTaskReleaseSize = kHeaderSize + kRelaySize + 29;
constexpr std::uint8_t kMaxReleaseReasonCode = 8;   // 和 cbba_core::kMaxReleaseReason 一致（cbba_comm.cpp 有 static_assert）

struct TaskReleaseBody
{
  RelayHeader relay;
  std::uint64_t task_id{0};
  std::uint16_t revision{0};
  std::uint16_t executor{0};
  std::uint64_t assign_version{0};
  std::uint8_t reason{0};
  std::uint64_t t_ms{0};
};

// 編碼成完整封包。origin_id、executor、task_id 不合法、assign_version 0、reason 超過範圍時丟出 std::invalid_argument
std::vector<std::uint8_t> encodeTaskRelease(Header header, const TaskReleaseBody & body);

std::optional<TaskReleaseBody> decodeTaskRelease(const std::uint8_t * data, std::size_t size);
inline std::optional<TaskReleaseBody> decodeTaskRelease(const std::vector<std::uint8_t> & bytes)
{
  return decodeTaskRelease(bytes.data(), bytes.size());
}

}  // namespace cbba_core::wire
