#pragma once

#include <array>
#include <atomic>

namespace robot_common
{
// Single producer, single consumer. Unread snapshots can be overwritten.
// Only the middle slot changes ownership between threads.
template <typename T>
class TripleBuffer
{
public:
  TripleBuffer() = default;

  // Copy the initial layout into every slot before starting either thread.
  explicit TripleBuffer(const T& initial) : slots_{ initial, initial, initial }
  {
  }

  TripleBuffer(const TripleBuffer&) = delete;
  TripleBuffer& operator=(const TripleBuffer&) = delete;

  // Producer only. Fill a complete snapshot, then stop using this reference at publish().
  T& write_buffer() noexcept
  {
    return slots_[write_index_];
  }

  void publish() noexcept
  {
    // Release the completed frame and acquire a slot the consumer has finished reading.
    write_index_ = middle_.exchange(write_index_ | kPublished, std::memory_order_acq_rel) & ~kPublished;
  }

  // Consumer only. With no new publication the current read slot stays valid.
  bool try_acquire() noexcept
  {
    if((middle_.load(std::memory_order_relaxed) & kPublished) == 0)
    {
      return false;
    }
    // Only this consumer clears kPublished. A concurrent publish can only give us a newer frame.
    read_index_ = middle_.exchange(read_index_, std::memory_order_acq_rel) & ~kPublished;
    return true;
  }

  // The reference remains valid until the next successful try_acquire().
  const T& read_buffer() const noexcept
  {
    return slots_[read_index_];
  }

private:
  static_assert(std::atomic<unsigned int>::is_always_lock_free, "TripleBuffer requires lock-free atomic indices");
  // Bits 0 and 1 hold the slot index. Exchange the new-frame flag with the index in one operation.
  static constexpr unsigned int kPublished = 1u << 2;

  std::array<T, 3> slots_{};
  unsigned int write_index_{ 0 };
  std::atomic<unsigned int> middle_{ 1 };
  unsigned int read_index_{ 2 };
};
}  // namespace robot_common
