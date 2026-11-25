#include "cbba_core/wire_task_release.hpp"

#include <stdexcept>

#include "cbba_core/types.hpp"
#include "cbba_core/wire_io.hpp"

namespace cbba_core::wire
{

namespace
{
bool validBody(const TaskReleaseBody & b)
{
  return validAgentId(b.relay.origin_id) && validAgentId(b.executor) && cbba_core::validTaskId(b.task_id) &&
         b.assign_version != 0 && b.reason <= kMaxReleaseReasonCode;
}
}  // namespace

std::vector<std::uint8_t> encodeTaskRelease(Header header, const TaskReleaseBody & b)
{
  if (!validBody(b)) {
    throw std::invalid_argument("invalid TASK_RELEASE body");
  }
  header.type = PacketType::TASK_RELEASE;
  std::vector<std::uint8_t> out;
  out.reserve(kTaskReleaseSize);
  appendHeader(out, header);
  appendRelay(out, b.relay);
  ByteWriter w(out);
  w.u64(b.task_id);
  w.u16(b.revision);
  w.u16(b.executor);
  w.u64(b.assign_version);
  w.u8(b.reason);
  w.u64(b.t_ms);
  finishPacket(out);
  return out;
}

std::optional<TaskReleaseBody> decodeTaskRelease(const std::uint8_t * data, std::size_t size)
{
  const auto header = parseHeader(data, size);
  if (!header || header->type != PacketType::TASK_RELEASE || size != kTaskReleaseSize) {
    return std::nullopt;
  }
  const auto relay = parseRelay(data, size);
  if (!relay) {
    return std::nullopt;
  }
  ByteReader r(data, size, kHeaderSize + kRelaySize);
  TaskReleaseBody b;
  b.relay = *relay;
  b.task_id = r.u64();
  b.revision = r.u16();
  b.executor = r.u16();
  b.assign_version = r.u64();
  b.reason = r.u8();
  b.t_ms = r.u64();
  if (!r.ok() || !validBody(b)) {
    return std::nullopt;
  }
  return b;
}

}  // namespace cbba_core::wire
