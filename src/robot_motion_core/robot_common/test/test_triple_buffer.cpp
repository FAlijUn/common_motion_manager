#include <robot_common/triple_buffer.hpp>

#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <cstdint>
#include <thread>
#include <vector>

namespace
{
TEST(TripleBuffer, OnlyPublishedFramesAreVisible)
{
  robot_common::TripleBuffer<int> buffer;
  EXPECT_EQ(buffer.read_buffer(), 0);
  buffer.write_buffer() = 42;
  EXPECT_FALSE(buffer.try_acquire());
  EXPECT_EQ(buffer.read_buffer(), 0);

  buffer.publish();
  ASSERT_TRUE(buffer.try_acquire());
  EXPECT_EQ(buffer.read_buffer(), 42);
  EXPECT_FALSE(buffer.try_acquire());
  EXPECT_EQ(buffer.read_buffer(), 42);
}

TEST(TripleBuffer, KeepsTheReadersFrameAndSkipsIntermediatePublications)
{
  robot_common::TripleBuffer<int> buffer(7);
  const int& held = buffer.read_buffer();
  EXPECT_FALSE(buffer.try_acquire());
  for(int i = 1; i <= 1000; ++i)
  {
    buffer.write_buffer() = i;
    buffer.publish();
    EXPECT_EQ(held, 7);
  }
  ASSERT_TRUE(buffer.try_acquire());
  EXPECT_EQ(buffer.read_buffer(), 1000);
  EXPECT_FALSE(buffer.try_acquire());
}

TEST(TripleBuffer, RotatesThreePreallocatedSlots)
{
  robot_common::TripleBuffer<std::vector<double>> buffer(std::vector<double>(29, 0.0));
  std::array<const double*, 3> storage{};
  for(std::size_t i = 0; i < 30; ++i)
  {
    auto& output = buffer.write_buffer();
    ASSERT_EQ(output.size(), 29u);
    if(i < storage.size())
    {
      storage[i] = output.data();
    }
    EXPECT_EQ(output.data(), storage[i % storage.size()]);
    output[0] = static_cast<double>(i);
    buffer.publish();
    ASSERT_TRUE(buffer.try_acquire());
    EXPECT_EQ(buffer.read_buffer().data(), storage[i % storage.size()]);
    EXPECT_DOUBLE_EQ(buffer.read_buffer()[0], static_cast<double>(i));
  }
  EXPECT_NE(storage[0], storage[1]);
  EXPECT_NE(storage[1], storage[2]);
  EXPECT_NE(storage[2], storage[0]);
}

TEST(TripleBuffer, ExchangesNonCopyablePayloadsInPlace)
{
  struct Frame
  {
    Frame() = default;
    Frame(const Frame&) = delete;
    Frame& operator=(const Frame&) = delete;
    int value{};
  };
  robot_common::TripleBuffer<Frame> buffer;
  buffer.write_buffer().value = 17;
  buffer.publish();
  ASSERT_TRUE(buffer.try_acquire());
  EXPECT_EQ(buffer.read_buffer().value, 17);
}

TEST(TripleBuffer, ConcurrentSnapshotsAreCompleteAndMonotonic)
{
  struct Frame
  {
    std::uint64_t sequence{};
    std::array<std::uint64_t, 64> values{};
  };
  constexpr std::uint64_t kFrames = 200000;
  robot_common::TripleBuffer<Frame> buffer;
  std::atomic<bool> done{ false };
  std::thread producer([&] {
    for(std::uint64_t sequence = 1; sequence <= kFrames; ++sequence)
    {
      auto& frame = buffer.write_buffer();
      frame.sequence = sequence;
      frame.values.fill(sequence);
      buffer.publish();
    }
    done.store(true, std::memory_order_release);
  });

  std::uint64_t last = 0;
  bool consistent = true;
  const auto consume = [&] {
    if(buffer.try_acquire())
    {
      const auto& frame = buffer.read_buffer();
      consistent &= frame.sequence > last;
      last = frame.sequence;
      for(const auto value : frame.values)
      {
        consistent &= value == last;
      }
    }
  };
  while(!done.load(std::memory_order_acquire))
  {
    consume();
  }
  producer.join();
  consume();
  EXPECT_TRUE(consistent);
  EXPECT_EQ(last, kFrames);
  EXPECT_FALSE(buffer.try_acquire());
}
}  // namespace
