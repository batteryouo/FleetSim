#pragma once

#include <fleetsim/core.hpp>

namespace fleetsim::core {

class Transport {
public:
  Transport() = default;
  ~Transport();
  Transport(const Transport&) = delete;
  Transport& operator=(const Transport&) = delete;

  Result connect(std::string_view endpoint, std::chrono::milliseconds timeout);
  Result request(std::string_view payload, std::string& reply);
  void close() noexcept;
  bool open() const noexcept { return socket_ != nullptr; }

private:
  Result error(int code);
  void* context_ = nullptr;
  void* socket_ = nullptr;
};

}  // namespace fleetsim::core
