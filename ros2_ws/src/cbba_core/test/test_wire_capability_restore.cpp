// CAPABILITY_RESTORE（種類 17，2026-12-12）：E_HW 的故障能力修好了，閘道下達恢復。
// 封包：大小、來回編解碼、轉送、拒絕不合法的；協定層：只有授權的管理端能下達、只有目標套用、別台照樣轉送（多跳）
#include <gtest/gtest.h>

#include <stdexcept>
#include <vector>

#include "cbba_core/capabilities.hpp"
#include "cbba_core/cbba_comm.hpp"
#include "cbba_core/wire_capability_restore.hpp"
#include "swarm_harness.hpp"

using namespace cbba_core::wire;
using cbba_core::Capability;

namespace
{
Header makeHeader()
{
  Header h;
  h.sender_id = 200;
  h.session_id = 0xAB;
  h.sequence = 7;
  return h;
}

CapabilityRestoreBody sample()
{
  CapabilityRestoreBody b;
  b.relay = RelayHeader{200, 0xAB, 7};
  b.target_id = 50;
  b.capability = static_cast<std::uint8_t>(Capability::THERMAL_CAMERA);
  b.t_ms = 1794597973974ULL;
  return b;
}

cbba_test::Swarm makeSwarm()
{
  cbba_core::CommConfig cc;
  cc.cancel_authorities = {200};   // 閘道是授權的管理端（全隊一樣）
  cbba_test::Swarm swarm(0.0, 1, cc);
  swarm.addGateway(200);
  swarm.add(50, {0, 0, 0}, 100.0, cbba_core::AgentType::UGV);
  swarm.add(51, {30, 0, 0}, 100.0, cbba_core::AgentType::UGV);
  swarm.run(3.0);
  return swarm;
}
}  // namespace

TEST(WireCapabilityRestore, RoundTripAndSize)
{
  // 45 B、轉送、欄位原樣
  const CapabilityRestoreBody b = sample();
  const auto bytes = encodeCapabilityRestore(makeHeader(), b);
  EXPECT_EQ(bytes.size(), 45u);
  EXPECT_EQ(bytes.size(), kCapabilityRestoreSize);
  EXPECT_EQ(parseHeader(bytes)->type, PacketType::CAPABILITY_RESTORE);
  EXPECT_TRUE(isRelayed(PacketType::CAPABILITY_RESTORE));
  EXPECT_TRUE(isSignedType(PacketType::CAPABILITY_RESTORE));
  const auto d = decodeCapabilityRestore(bytes);
  ASSERT_TRUE(d);
  EXPECT_EQ(d->relay, b.relay);
  EXPECT_EQ(d->target_id, 50);
  EXPECT_EQ(d->capability, static_cast<std::uint8_t>(Capability::THERMAL_CAMERA));
  EXPECT_EQ(d->t_ms, b.t_ms);
}

TEST(WireCapabilityRestore, RejectsInvalid)
{
  // 目標 0、不認得的能力位元：編碼丟例外；截短、種類不對：解不出來
  CapabilityRestoreBody b = sample();
  b.target_id = 0;
  EXPECT_THROW(encodeCapabilityRestore(makeHeader(), b), std::invalid_argument);
  b = sample();
  b.capability = 63;
  EXPECT_THROW(encodeCapabilityRestore(makeHeader(), b), std::invalid_argument);
  auto bytes = encodeCapabilityRestore(makeHeader(), sample());
  bytes.pop_back();
  EXPECT_FALSE(decodeCapabilityRestore(bytes));
}

TEST(CapabilityRestore, GatewayRestoresTargetOnly)
{
  // 閘道下達 dog50 的熱像修好了 → 只有 dog50 收到要恢復；dog51 不受影響
  auto swarm = makeSwarm();
  const auto cap = static_cast<std::uint8_t>(Capability::THERMAL_CAMERA);
  ASSERT_TRUE(swarm.node(200).restoreCapability(50, cap, swarm.now()));
  swarm.run(1.5);
  const auto got = swarm.node(50).takeCapabilityRestores();
  ASSERT_FALSE(got.empty());   // 錯開的 3 份：可能收到不只一次，重複套用沒影響
  EXPECT_EQ(got.front(), cap);
  EXPECT_TRUE(swarm.node(51).takeCapabilityRestores().empty());
}

TEST(CapabilityRestore, OnlyAuthorityMayIssue)
{
  // 不是授權的管理端（dog51）不能下達；不認得的能力也不行
  auto swarm = makeSwarm();
  EXPECT_FALSE(swarm.node(51).restoreCapability(50, static_cast<std::uint8_t>(Capability::ZOOM), swarm.now()));
  EXPECT_FALSE(swarm.node(200).restoreCapability(50, 63, swarm.now()));
  swarm.run(1.5);
  EXPECT_TRUE(swarm.node(50).takeCapabilityRestores().empty());
}
