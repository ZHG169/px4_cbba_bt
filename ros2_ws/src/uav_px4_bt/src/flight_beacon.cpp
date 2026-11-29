#include "uav_px4_bt/flight_beacon.hpp"

#include <algorithm>
#include <cmath>

#include "cbba_core/wire_io.hpp"

namespace uav_px4_bt
{

using cbba_core::wire::ByteReader;
using cbba_core::wire::ByteWriter;

std::vector<std::uint8_t> encodeBeacon(const Beacon & b)
{
  std::vector<std::uint8_t> out;
  out.reserve(kBeaconSize);
  ByteWriter w(out);
  w.u16(kBeaconMagic);
  w.u8(kBeaconVersion);
  w.u16(b.sender);
  w.u64(b.session);
  w.u32(b.sequence);
  w.u8(static_cast<std::uint8_t>((b.airborne ? 0x01 : 0x00) | (b.position_valid ? 0x02 : 0x00) |
    (b.busy ? 0x04 : 0x00) | (b.task_hover ? 0x08 : 0x00)));
  for (double v : {b.position.x, b.position.y, b.position.z, b.velocity.x, b.velocity.y, b.velocity.z}) {
    w.f32(static_cast<float>(v));
  }
  w.u16(b.patrol_goal);
  w.u16(static_cast<std::uint16_t>(std::clamp(b.patrol_hold * 10.0 + 0.5, 0.0, 65535.0)));
  for (double v : {b.intent.x, b.intent.y}) {
    const double cm = std::clamp(std::round(v * 100.0), -32767.0, 32767.0);
    w.u16(static_cast<std::uint16_t>(static_cast<std::int16_t>(cm)));
  }
  return out;
}

std::optional<Beacon> decodeBeacon(const std::uint8_t * data, std::size_t size)
{
  if (size != kBeaconSize && size != kBeaconSizeV2 && size != kBeaconSizeV1) {
    return std::nullopt;
  }
  ByteReader r(data, size);
  const std::uint16_t magic = r.u16();
  const std::uint8_t version = r.u8();
  const std::size_t expected = version == 3 ? kBeaconSize : version == 2 ? kBeaconSizeV2 :
    version == 1 ? kBeaconSizeV1 : 0;
  if (magic != kBeaconMagic || expected == 0 || size != expected) {
    return std::nullopt;
  }
  Beacon b;
  b.sender = r.u16();
  b.session = r.u64();
  b.sequence = r.u32();
  const std::uint8_t flags = r.u8();
  b.airborne = (flags & 0x01) != 0;
  b.position_valid = (flags & 0x02) != 0;
  b.busy = (flags & 0x04) != 0;
  b.task_hover = (flags & 0x08) != 0;
  b.position.x = r.f32();
  b.position.y = r.f32();
  b.position.z = r.f32();
  b.velocity.x = r.f32();
  b.velocity.y = r.f32();
  b.velocity.z = r.f32();
  if (version >= 2) {
    b.patrol_goal = r.u16();
    b.patrol_hold = r.u16() / 10.0;
  }
  if (version >= 3) {
    b.intent.x = static_cast<std::int16_t>(r.u16()) / 100.0;
    b.intent.y = static_cast<std::int16_t>(r.u16()) / 100.0;
    b.has_intent = true;
  }
  if (!r.ok() || b.sender == 0) {
    return std::nullopt;
  }
  return b;
}

bool NeighborTable::receive(const std::uint8_t * data, std::size_t size, double now)
{
  const auto b = decodeBeacon(data, size);
  if (!b || b->sender == self_id_) {
    return false;
  }
  const auto it = table_.find(b->sender);
  if (it != table_.end() && it->second.beacon.session == b->session &&
    static_cast<std::int32_t>(b->sequence - it->second.beacon.sequence) <= 0)
  {
    return false;   // 同一個 session 的舊封包（亂序）
  }
  table_[b->sender] = Entry{*b, now};
  return true;
}

std::vector<Neighbor> NeighborTable::neighbors(double now, double timeout) const
{
  std::vector<Neighbor> out;
  for (const auto & [id, e] : table_) {
    const double age = now - e.received;
    if (age > timeout || !e.beacon.airborne || !e.beacon.position_valid) {
      continue;
    }
    out.push_back(Neighbor{id, e.beacon.position, e.beacon.velocity, age, e.beacon.busy, e.beacon.task_hover,
      e.beacon.intent, e.beacon.has_intent});
  }
  return out;
}

std::vector<PatrolReservation> NeighborTable::reservations(double now) const
{
  std::vector<PatrolReservation> out;
  for (const auto & [id, e] : table_) {
    const double remain = e.received + e.beacon.patrol_hold - now;
    if (e.beacon.patrol_goal != 0 && remain > 0.0) {
      out.push_back(PatrolReservation{id, e.beacon.patrol_goal, remain});
    }
  }
  return out;
}

}  // namespace uav_px4_bt
