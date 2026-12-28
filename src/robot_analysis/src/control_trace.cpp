#include "robot_analysis/control_trace.hpp"

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <locale>
#include <stdexcept>
#include <string_view>
#include <system_error>
#include <thread>
#include <unistd.h>

namespace robot_analysis
{
namespace
{
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
std::atomic<unsigned> flush_generation{0};
static_assert(decltype(flush_generation)::is_always_lock_free);

void request_flush(int) noexcept
{
  flush_generation.fetch_add(1, std::memory_order_relaxed);
}

void install_flush_handler()
{
  // Process-wide while tracing is in use. A later USR1 between runs is harmless.
  static const bool installed = [] {
    struct sigaction action{};
    action.sa_handler = request_flush;
    sigemptyset(&action.sa_mask);
    action.sa_flags = SA_RESTART;
    if(sigaction(SIGUSR1, &action, nullptr) == -1)
    {
      throw std::system_error(errno, std::generic_category(), "install SIGUSR1 handler");
    }
    return true;
  }();
  (void)installed;
}

int64_t now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
}
}  // namespace

struct ControlTrace::Impl
{
  struct Sample
  {
    uint64_t cycle;
    int64_t cmd_ns, state_ns;
    std::vector<double> values;
  };

  explicit Impl(std::vector<hardware_interface::ResourceManager::CommandStatePair> channels)
    : pairs(std::move(channels)), previous(pairs.size()), queue(512)
  {
    for(auto& row : queue)
    {
      row.values.resize(2 * pairs.size());
    }
    install_flush_handler();
    std::string directory = "/tmp/robot_control_trace_" + std::to_string(getpid()) + "_XXXXXX";
    if(!mkdtemp(directory.data()))
    {
      throw std::system_error(errno, std::generic_category(), "create trace directory");
    }
    path = directory + "/cycles.csv";
    file.exceptions(std::ios::failbit | std::ios::badbit);
    file.imbue(std::locale::classic());
    file.open(path);
    file << std::setprecision(17) << "cmd_cycle,cmd_ns,state_ns";
    for(const auto& pair : pairs)
    {
      // CSV quotes are doubled (hardware names can be supplied by a plugin).
      auto key = pair.first.get_name();
      for(size_t i = 0; (i = key.find('"', i)) != std::string::npos; i += 2)
      {
        key.insert(i, 1, '"');
      }
      file << ",\"cmd/" << key << "\",\"state/" << key << '"';
    }
    file << '\n' << std::flush;
    writer = std::thread([this] { drain(); });
    std::fprintf(stderr, "[robot_analysis] recording %s (SIGUSR1 to flush)\n", path.c_str());
  }

  ~Impl()
  {
    // Owner has joined the only producer. The writer can drain the final batch.
    stopping.store(true, std::memory_order_release);
    writer.join();
  }

  void drain() noexcept
  {
    try {
      unsigned generation = 0;
      auto last_flush = Clock::now();
      for(;;)
      {
        const bool finishing = stopping.load(std::memory_order_acquire);
        const auto requested = flush_generation.load(std::memory_order_relaxed);
        const auto end = head.load(std::memory_order_acquire);
        for(auto i = tail.load(std::memory_order_relaxed); i < end; ++i)
        {
          const auto& row = queue[i % queue.size()];
          file << row.cycle << ',' << row.cmd_ns << ',' << row.state_ns;
          for(const auto value : row.values)
          {
            file << ',' << value;
          }
          file << '\n';
        }
        tail.store(end, std::memory_order_release);
        if(finishing)
        {
          break;
        }
        if(generation != requested || Clock::now() - last_flush >= 1s)
        {
          file.flush();
          if(generation != requested)
          {
            std::fprintf(stderr, "[robot_analysis] flushed %s\n", path.c_str());
          }
          generation = requested;
          last_flush = Clock::now();
        }
        std::this_thread::sleep_for(10ms);
      }
      file << "# dropped_pairs=" << dropped << '\n';
      file.close();
      std::fprintf(stderr, "[robot_analysis] closed %s (dropped pairs: %zu)\n", path.c_str(), dropped);
    } catch (const std::exception& e) {
      std::fprintf(stderr, "[robot_analysis] trace I/O failed for %s: %s\n", path.c_str(), e.what());
    }
  }

  const std::vector<hardware_interface::ResourceManager::CommandStatePair> pairs;
  std::vector<double> previous;
  uint64_t cycle = 0;
  int64_t cmd_ns = 0;
  bool pending = false;
  size_t dropped = 0;
  std::vector<Sample> queue;
  std::atomic<size_t> head{0}, tail{0};
  std::atomic<bool> stopping{false};
  std::ofstream file;
  std::string path;
  std::thread writer;
};

std::unique_ptr<ControlTrace> ControlTrace::open(const hardware_interface::ResourceManager& resources)
{
  const auto* value = std::getenv("ROBOT_CONTROL_TRACE_ENABLED");
  if(!value || (std::string_view(value) != "1" && std::string_view(value) != "true"))
  {
    return {};
  }
  try {
    auto pairs = resources.command_state_pairs();
    if(pairs.empty())
    {
      throw std::runtime_error("no matching hardware command and state interfaces");
    }
    return std::unique_ptr<ControlTrace>(new ControlTrace(std::make_unique<Impl>(std::move(pairs))));
  } catch (const std::exception& e) {
    std::fprintf(stderr, "[robot_analysis] trace disabled: %s\n", e.what());
    return {};
  }
}

ControlTrace::ControlTrace(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}
ControlTrace::~ControlTrace() = default;

const std::string& ControlTrace::path() const noexcept
{
  return impl_->path;
}

void ControlTrace::before_write()
{
  auto& s = *impl_;
  s.cmd_ns = now_ns();
  ++s.cycle;
  for(size_t i = 0; i < s.pairs.size(); ++i)
  {
    s.previous[i] = s.pairs[i].first.get_value();
  }
  s.pending = true;
}

void ControlTrace::after_read(bool success)
{
  auto& s = *impl_;
  if(!s.pending)
  {
    return;
  }
  s.pending = false;
  if(!success)
  {
    return;
  }
  const auto head = s.head.load(std::memory_order_relaxed);
  if(head - s.tail.load(std::memory_order_acquire) == s.queue.size())
  {
    ++s.dropped;
    return;
  }
  auto& row = s.queue[head % s.queue.size()];
  row.state_ns = now_ns();
  row.cycle = s.cycle;
  row.cmd_ns = s.cmd_ns;
  for(size_t i = 0; i < s.pairs.size(); ++i)
  {
    row.values[2 * i] = s.previous[i];
    row.values[2 * i + 1] = s.pairs[i].second.get_value();
  }
  s.head.store(head + 1, std::memory_order_release);
}

void ControlTrace::discard_command() noexcept
{
  impl_->pending = false;
}
}  // namespace robot_analysis
