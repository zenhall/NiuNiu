// The OTA image check's streaming search (niu_net.cpp), pure so that test/run_native.sh covers it.
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace niu {

// Finds `needle` (< 32 bytes) in a stream of chunks, also where it straddles two: the seam (the previous chunk's last
// len-1 bytes + this chunk's first len-1) is searched on its own, then the chunk itself.
class TagFinder {
 public:
  explicit TagFinder(const char* needle) : needle_(needle), len_(strlen(needle)) {}
  void Feed(const uint8_t* d, size_t n) {
    if (found_ || n == 0) return;
    uint8_t seam[64];
    const size_t head = n < len_ - 1 ? n : len_ - 1;
    memcpy(seam, carry_, carried_);
    memcpy(seam + carried_, d, head);
    found_ = Find(seam, carried_ + head) || Find(d, n);
    // keep the last len-1 bytes of (carry + chunk)
    const size_t keep = len_ - 1;
    if (n >= keep) {
      memcpy(carry_, d + n - keep, keep);
      carried_ = keep;
    } else {
      const size_t total = carried_ + n, drop = total > keep ? total - keep : 0;
      memmove(carry_, carry_ + drop, carried_ - drop);
      memcpy(carry_ + carried_ - drop, d, n);
      carried_ = total - drop;
    }
  }
  bool found() const { return found_; }

 private:
  bool Find(const uint8_t* h, size_t n) const {
    for (size_t i = 0; i + len_ <= n; ++i) {
      if (h[i] == static_cast<uint8_t>(needle_[0]) && memcmp(h + i, needle_, len_) == 0) return true;
    }
    return false;
  }

  const char* needle_;
  size_t len_;
  uint8_t carry_[32] = {};
  size_t carried_ = 0;
  bool found_ = false;
};

}  // namespace niu
