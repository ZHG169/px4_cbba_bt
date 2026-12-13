#include "cbba_core/wire_capability_restore.hpp"

#include <stdexcept>

#include "cbba_core/capabilities.hpp"
#include "cbba_core/wire_io.hpp"

namespace cbba_core::wire
{

namespace
{
bool validBody(const CapabilityRestoreBody & b)
{
  return validAgentId(b.relay.origin_id) && validAgentId(b.target_id) &&
         b.capability <= static_cast<std::uint8_t>(cbba_core::Capability::COMM_RELAY);
}
}  // namespace

std::vector<std::uint8_t> encodeCapabilityRestore(Header header, const CapabilityRestoreBody & b)
{
  if (!validBody(b)) {
    throw std::invalid_argument("invalid CAPABILITY_RESTORE body");
  }
  header.type = PacketType::CAPABILITY_RESTORE;
  std::vector<std::uint8_t> out;
  out.reserve(kCapabilityRestoreSize);
  appendHeader(out, header);
  appendRelay(out, b.relay);
  ByteWriter w(out);
  w.u16(b.target_id);
  w.u8(b.capability);
  w.u64(b.t_ms);
  finishPacket(out);
  return out;
}

std::optional<CapabilityRestoreBody> decodeCapabilityRestore(const std::uint8_t * data, std::size_t size)
{
  const auto header = parseHeader(data, size);
  if (!header || header->type != PacketType::CAPABILITY_RESTORE || size != kCapabilityRestoreSize) {
    return std::nullopt;
  }
  const auto relay = parseRelay(data, size);
  if (!relay) {
    return std::nullopt;
  }
  ByteReader r(data, size, kHeaderSize + kRelaySize);
  CapabilityRestoreBody b;
  b.relay = *relay;
  b.target_id = r.u16();
  b.capability = r.u8();
  b.t_ms = r.u64();
  if (!r.ok() || !validBody(b)) {
    return std::nullopt;
  }
  return b;
}

}  // namespace cbba_core::wire
