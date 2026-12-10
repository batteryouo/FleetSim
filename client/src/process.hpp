#pragma once

#include <fleetsim/core.hpp>

namespace fleetsim::core {

class WorldProcess {
public:
  WorldProcess() = default;
  ~WorldProcess();
  WorldProcess(const WorldProcess&) = delete;
  WorldProcess& operator=(const WorldProcess&) = delete;

  Result start(const LaunchOptions& options, std::string& endpoint);
  void stop(std::chrono::milliseconds timeout) noexcept;
  bool exited() noexcept { return wait(std::chrono::milliseconds(0)); }
  std::string log() const;

private:
  Result spawn(const std::filesystem::path& executable,
               const std::vector<std::filesystem::path>& arguments);
  bool wait(std::chrono::milliseconds timeout) noexcept;

#ifdef _WIN32
  void* handle_ = nullptr;
#else
  int pid_ = -1;
#endif
  std::filesystem::path directory_;
  std::filesystem::path endpoint_file_;
  std::filesystem::path log_file_;
  bool keep_log_ = false;
};

}  // namespace fleetsim::core
