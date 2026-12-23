#ifndef LSM10_SCAN_PACKET_H
#define LSM10_SCAN_PACKET_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

namespace ls {

// M10 distance packet: A5 5A, start angle, speed, 42 fixed angular samples.
constexpr int packet_size = 90;
constexpr int samples_per_packet = 42;
constexpr int samples_per_scan = 1008;

using DistancePacket = std::array<std::uint8_t, packet_size>;

inline unsigned word(const DistancePacket& packet, int offset)
{
  return unsigned(packet[offset]) * 256 + packet[offset + 1];
}

class PacketStream {
 public:
  void append(const char* bytes, int count)
  {
    if (count > 0) pending_.insert(pending_.end(), bytes, bytes + count);
  }

  bool next(DistancePacket& packet)
  {
    while (pending_.size() >= 2) {
      if (pending_[0] != 0xA5 || pending_[1] != 0x5A) {
        pending_.erase(pending_.begin());
        continue;
      }
      if (pending_.size() < packet_size) return false;
      std::copy_n(pending_.begin(), packet_size, packet.begin());
      // M10 每圈有一帧把 8° 报成 368°(回绕延迟), 属正常帧, 由消费方取模;
      // 只拒绝超出两周(720°)的值和零转速这类真垃圾。
      if (word(packet, 2) >= 72000 || word(packet, 4) == 0) {
        pending_.erase(pending_.begin());
        continue;
      }
      pending_.erase(pending_.begin(), pending_.begin() + packet_size);
      return true;
    }
    return false;
  }

 private:
  std::vector<std::uint8_t> pending_;
};

// Keep the driver's existing reversed angular convention, including the scan seam.
inline int scan_index(double start_degree, int sample)
{
  const int step = static_cast<int>(std::lround(start_degree * samples_per_scan / 360.0));
  return (2 * samples_per_scan - step - sample) % samples_per_scan;
}

}  // namespace ls
#endif
