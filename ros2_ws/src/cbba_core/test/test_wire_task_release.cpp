// TASK_RELEASE（種類 16，2026-11-25，事件狀態確認）：大小、來回編解碼、轉送、拒絕不合法的
#include <gtest/gtest.h>

#include <stdexcept>
#include <vector>

#include "cbba_core/cbba_comm.hpp"
#include "cbba_core/types.hpp"
#include "cbba_core/wire_task_release.hpp"

using namespace cbba_core::wire;

namespace
{
Header makeHeader()
{
  Header h;
  h.sender_id = 50;
  h.session_id = 0xAB;
  h.sequence = 7;
  return h;
}

TaskReleaseBody sample()
{
  TaskReleaseBody b;
  b.relay = RelayHeader{50, 0xAB, 7};
  b.task_id = cbba_core::makeTaskId(200, 3, 17);
  b.revision = 2;
  b.executor = 50;
  b.assign_version = 9;
  b.reason = static_cast<std::uint8_t>(cbba_core::ReleaseReason::MANUAL_TAKEOVER);
  b.t_ms = 1794597973974ULL;
  return b;
}
}  // namespace

TEST(WireTaskRelease, RoundTripAndSize)
{
  // 63 B、轉送、欄位原樣
  const TaskReleaseBody b = sample();
  const auto bytes = encodeTaskRelease(makeHeader(), b);
  EXPECT_EQ(bytes.size(), 63u);
  EXPECT_EQ(bytes.size(), kTaskReleaseSize);
  EXPECT_EQ(parseHeader(bytes)->type, PacketType::TASK_RELEASE);
  EXPECT_TRUE(isRelayed(PacketType::TASK_RELEASE));
  const auto d = decodeTaskRelease(bytes);
  ASSERT_TRUE(d);
  EXPECT_EQ(d->relay, b.relay);
  EXPECT_EQ(d->task_id, b.task_id);
  EXPECT_EQ(d->revision, 2);
  EXPECT_EQ(d->executor, 50);
  EXPECT_EQ(d->assign_version, 9u);
  EXPECT_EQ(d->reason, b.reason);
  EXPECT_EQ(d->t_ms, b.t_ms);
  // 替失聯的持有者撤銷：送出者（origin）和 executor 不同
  TaskReleaseBody lost = sample();
  lost.relay.origin_id = 51;
  lost.reason = static_cast<std::uint8_t>(cbba_core::ReleaseReason::LOST_COMMUNICATION);
  const auto l = decodeTaskRelease(encodeTaskRelease(makeHeader(), lost));
  ASSERT_TRUE(l);
  EXPECT_EQ(l->relay.origin_id, 51);
  EXPECT_EQ(l->executor, 50);
  static_assert(kMaxReleaseReasonCode == cbba_core::kMaxReleaseReason, "兩邊的上限要一致");
}

TEST(WireTaskRelease, RejectsInvalid)
{
  // executor 0、task_id 不合法、版本 0、原因超過範圍；截斷、多出位元組、解碼時原因超過範圍
  TaskReleaseBody b = sample();
  b.executor = 0;
  EXPECT_THROW(encodeTaskRelease(makeHeader(), b), std::invalid_argument);
  b = sample();
  b.task_id = 0;
  EXPECT_THROW(encodeTaskRelease(makeHeader(), b), std::invalid_argument);
  b = sample();
  b.assign_version = 0;
  EXPECT_THROW(encodeTaskRelease(makeHeader(), b), std::invalid_argument);
  b = sample();
  b.reason = 9;
  EXPECT_THROW(encodeTaskRelease(makeHeader(), b), std::invalid_argument);

  auto bytes = encodeTaskRelease(makeHeader(), sample());
  auto cut = bytes;
  cut.pop_back();
  EXPECT_FALSE(decodeTaskRelease(cut));
  auto extra = bytes;
  extra.push_back(0);
  EXPECT_FALSE(decodeTaskRelease(extra));
  auto bad = bytes;
  bad[kHeaderSize + kRelaySize + 20] = 9;   // reason
  EXPECT_FALSE(decodeTaskRelease(bad));
}
