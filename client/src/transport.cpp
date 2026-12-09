#include "transport.hpp"

#include <zmq.h>

#include <cerrno>
#include <climits>
#include <memory>

namespace fleetsim::core {

Transport::~Transport() {
  close();
}

Result Transport::connect(std::string_view endpoint, std::chrono::milliseconds timeout) {
  if (endpoint.empty() || endpoint.find('\0') != std::string_view::npos ||
      timeout.count() < 0 || timeout.count() > INT_MAX) {
    return {Status::invalid_argument, "Expected an endpoint and a nonnegative ZeroMQ timeout"};
  }
  context_ = zmq_ctx_new();
  if (!context_) {
    return error(zmq_errno());
  }
  socket_ = zmq_socket(context_, ZMQ_REQ);
  if (!socket_) {
    return error(zmq_errno());
  }
  const int linger = 0;
  const int timeout_ms = static_cast<int>(timeout.count());
  if (zmq_setsockopt(socket_, ZMQ_LINGER, &linger, sizeof(linger)) != 0 ||
      zmq_setsockopt(socket_, ZMQ_SNDTIMEO, &timeout_ms, sizeof(timeout_ms)) != 0 ||
      zmq_setsockopt(socket_, ZMQ_RCVTIMEO, &timeout_ms, sizeof(timeout_ms)) != 0 ||
      zmq_connect(socket_, std::string(endpoint).c_str()) != 0) {
    return error(zmq_errno());
  }
  return {};
}

Result Transport::request(std::string_view payload, std::string& reply) {
  if (!open()) {
    return {Status::io, "The transport is closed"};
  }
  if (zmq_send(socket_, payload.data(), payload.size(), 0) < 0) {
    return error(zmq_errno());
  }
  zmq_msg_t message;
  if (zmq_msg_init(&message) != 0) {
    return error(zmq_errno());
  }
  const std::unique_ptr<zmq_msg_t, decltype(&zmq_msg_close)> guard(&message, zmq_msg_close);
  if (zmq_msg_recv(&message, socket_, 0) < 0) {
    return error(zmq_errno());
  }
  if (zmq_msg_more(&message)) {
    close();
    return {Status::malformed, "Expected one frame in World reply"};
  }
  reply.assign(static_cast<const char*>(zmq_msg_data(&message)), zmq_msg_size(&message));
  return {};
}

Result Transport::error(int code) {
  close();
  if (code == EAGAIN) {
    return {Status::timeout, "The World did not reply in time"};
  }
  return {Status::io, zmq_strerror(code)};
}

void Transport::close() noexcept {
  if (socket_) {
    zmq_close(socket_);
    socket_ = nullptr;
  }
  if (context_) {
    while (zmq_ctx_term(context_) < 0 && zmq_errno() == EINTR) {}
    context_ = nullptr;
  }
}

}  // namespace fleetsim::core
