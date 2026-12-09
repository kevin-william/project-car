#pragma once
#include <cerrno>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace car {
enum class CommandKind { invalid, status, heartbeat, center, gimbal, arm, drive, stop };
struct Command {
  CommandKind kind = CommandKind::invalid;
  double pan = 0, tilt = 0, linear = 0, turn = 0;
  uint64_t session = 0;
  uint32_t sequence = 0;
};
inline const char *skipSpace(const char *p) {
  while (*p && std::isspace(static_cast<unsigned char>(*p))) ++p;
  return p;
}
inline bool number(const char *&p, double &value) {
  p = skipSpace(p); char *end = nullptr; errno = 0;
  value = std::strtod(p, &end);
  if (end == p || errno == ERANGE || !std::isfinite(value)) return false;
  p = end; return true;
}
inline bool separator(const char *p) { return *p && std::isspace(static_cast<unsigned char>(*p)); }
inline int hexDigit(char value) {
  if (value >= '0' && value <= '9') return value - '0';
  if (value >= 'a' && value <= 'f') return value - 'a' + 10;
  if (value >= 'A' && value <= 'F') return value - 'A' + 10;
  return -1;
}
inline bool hexWord(const char *p, unsigned length, uint64_t &out) {
  out = 0;
  for (unsigned i = 0; i < length; ++i) {
    const int digit = hexDigit(p[i]); if (digit < 0) return false;
    out = (out << 4) | unsigned(digit);
  }
  return true;
}
inline Command parseCommand(const char *line) {
  Command result;
  const char *p = skipSpace(line), *end = p;
  while (*end && !std::isspace(static_cast<unsigned char>(*end))) ++end;
  const auto size = end - p;
  if (!*skipSpace(end)) {
    if (size == 6 && !std::strncmp(p, "status", 6)) result.kind = CommandKind::status;
    if (size == 9 && !std::strncmp(p, "heartbeat", 9)) result.kind = CommandKind::heartbeat;
    if (size == 6 && !std::strncmp(p, "center", 6)) result.kind = CommandKind::center;
    if (size == 3 && !std::strncmp(p, "arm", 3)) result.kind = CommandKind::arm;
    if (size == 4 && !std::strncmp(p, "stop", 4)) result.kind = CommandKind::stop;
  } else if (size == 6 && !std::strncmp(p, "gimbal", 6)) {
    p = end;
    if (number(p, result.pan) && separator(p) && number(p, result.tilt) && !*skipSpace(p)) result.kind = CommandKind::gimbal;
  } else if (size == 5 && !std::strncmp(p, "drive", 5)) {
    p = skipSpace(end);
    if (std::strlen(p) < 17 || !hexWord(p, 16, result.session) || !separator(p + 16)) return result;
    p = skipSpace(p + 16);
    if (!std::isdigit(static_cast<unsigned char>(*p))) return result;
    uint64_t seq = 0;
    while (std::isdigit(static_cast<unsigned char>(*p))) {
      seq = seq * 10 + unsigned(*p++ - '0'); if (seq > UINT32_MAX) return result;
    }
    if (!separator(p)) return result;
    result.sequence = uint32_t(seq);
    if (number(p, result.linear) && separator(p) && number(p, result.turn) && !*skipSpace(p)) result.kind = CommandKind::drive;
  }
  return result;
}
template<unsigned Capacity> class BoundedLineReader {
 public:
  enum class Event { none, ready, rejected };
  Event feed(char byte) {
    if (byte == '\n' || byte == '\r') {
      if (!used_ && !rejected_) return Event::none;
      line_[used_] = '\0'; const bool bad = rejected_;
      used_ = 0; rejected_ = false;
      return bad ? Event::rejected : Event::ready;
    }
    if (rejected_) return Event::none;
    if ((static_cast<unsigned char>(byte) < 32 && byte != '\t') ||
        static_cast<unsigned char>(byte) > 126 || used_ == Capacity - 1) rejected_ = true;
    else line_[used_++] = byte;
    return Event::none;
  }
  char *line() { return line_; }
 private:
  static_assert(Capacity > 1, "line buffer too small");
  char line_[Capacity] = {};
  unsigned used_ = 0;
  bool rejected_ = false;
};
using LineReader = BoundedLineReader<96>;
inline uint32_t crc32(const char *data, unsigned size) {
  uint32_t value = 0xffffffffU;
  for (unsigned i = 0; i < size; ++i) {
    value ^= static_cast<unsigned char>(data[i]);
    for (unsigned bit = 0; bit < 8; ++bit) value = (value >> 1) ^ (0xedb88320U & (0U - (value & 1U)));
  }
  return ~value;
}
inline bool encodeFrame(char *out, unsigned capacity, uint32_t id, const char *payload) {
  const int size = std::snprintf(out, capacity, "v1 %08lx %s", static_cast<unsigned long>(id), payload);
  if (size < 0 || unsigned(size) + 11 > capacity) return false;
  const uint32_t crc = crc32(out, unsigned(size));
  return std::snprintf(out + size, capacity - size, " %08lx\n", static_cast<unsigned long>(crc)) == 10;
}
inline bool decodeFrame(char *line, uint32_t &id, const char *&payload) {
  const unsigned length = std::strlen(line);
  if (length < 22 || std::strncmp(line, "v1 ", 3) || line[11] != ' ') return false;
  char *last = std::strrchr(line, ' ');
  if (!last || last < line + 13 || std::strlen(last + 1) != 8) return false;
  uint64_t request_id, checksum;
  if (!hexWord(line + 3, 8, request_id) || !hexWord(last + 1, 8, checksum) ||
      crc32(line, unsigned(last - line)) != checksum) return false;
  *last = '\0'; id = uint32_t(request_id); payload = line + 12;
  return true;
}
}  // namespace car
