#include "process.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <random>
#include <system_error>
#include <thread>
#include <type_traits>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <cerrno>
#include <fcntl.h>
#include <signal.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>
extern char** environ;
#endif

namespace fleetsim::core {
namespace {

namespace fs = std::filesystem;
using namespace std::chrono_literals;

std::string read_text(const fs::path& path) {
  std::ifstream file(path, std::ios::binary);
  if (!file) {
    return {};
  }
  return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}

fs::path env_path(const char* name) {
#ifdef _WIN32
  const auto key = fs::path(name).wstring();
  std::wstring value(GetEnvironmentVariableW(key.c_str(), nullptr, 0), L'\0');
  if (value.empty()) {
    return {};
  }
  const auto size = GetEnvironmentVariableW(key.c_str(), value.data(), static_cast<DWORD>(value.size()));
  if (size >= value.size()) {
    return {};
  }
  value.resize(size);
  return value;
#else
  const char* value = std::getenv(name);
  return value ? fs::path(value) : fs::path{};
#endif
}

bool executable_file(const fs::path& path) {
  std::error_code error;
  if (!fs::is_regular_file(path, error)) {
    return false;
  }
#ifdef _WIN32
  return true;
#else
  return access(path.c_str(), X_OK) == 0;
#endif
}

fs::path on_path(const fs::path& name) {
  const auto search = env_path("PATH").native();
#ifdef _WIN32
  constexpr wchar_t delimiter = L';';
  constexpr wchar_t quote = L'"';
  const auto filename = name.has_extension() ? name : fs::path(name.native() + L".exe");
#else
  constexpr char delimiter = ':';
  constexpr char quote = '"';
  const auto& filename = name;
#endif
  for (size_t start = 0; start <= search.size();) {
    const size_t end = search.find(delimiter, start);
    auto entry = search.substr(start, end - start);
    if (entry.size() > 1 && entry.front() == quote && entry.back() == quote) {
      entry = entry.substr(1, entry.size() - 2);
    }
    const auto candidate = fs::path(entry) / filename;
    if (executable_file(candidate)) {
      return fs::absolute(candidate);
    }
    if (end == search.npos) {
      break;
    }
    start = end + 1;
  }
  return {};
}

fs::path find_godot(fs::path explicit_path) {
  if (explicit_path.empty()) {
    explicit_path = env_path("GODOT_BIN");
  }
  if (!explicit_path.empty()) {
    if (executable_file(explicit_path)) {
      return fs::absolute(explicit_path);
    }
    return explicit_path.has_parent_path() ? fs::path{} : on_path(explicit_path);
  }
  auto godot = on_path("godot");
  return godot.empty() ? on_path("godot4") : godot;
}

fs::path make_directory() {
  const auto base = fs::temp_directory_path();
  std::random_device random;
  for (int attempt = 0; attempt < 16; ++attempt) {
    auto path = base / ("fleetsim-world-" + std::to_string(random()) + "-" + std::to_string(random()));
    if (fs::create_directory(path)) {
      return path;
    }
  }
  throw std::runtime_error("Cannot create a unique World temporary directory");
}

std::string seconds(std::chrono::milliseconds timeout) {
  return std::to_string(timeout.count() / 1000) + "." +
    std::to_string(1000 + timeout.count() % 1000).substr(1);
}

#ifdef _WIN32
std::wstring quote_argument(const fs::path& arg) {
  std::wstring quoted = L"\"";
  size_t slashes = 0;
  for (const auto ch : arg.native()) {
    if (ch == L'\\') {
      ++slashes;
      continue;
    }
    quoted.append(ch == L'"' ? 2 * slashes + 1 : slashes, L'\\');
    slashes = 0;
    quoted += ch;
  }
  quoted.append(2 * slashes, L'\\');
  quoted += L'"';
  return quoted;
}

struct Handle {
  HANDLE value;
  ~Handle() { if (value != INVALID_HANDLE_VALUE) CloseHandle(value); }
};

Result windows_error(DWORD code) {
  return {Status::process, std::system_category().message(static_cast<int>(code))};
}
#endif
}  // namespace

WorldProcess::~WorldProcess() {
  stop(0ms);
  std::error_code error;
  fs::remove(endpoint_file_, error);
  if (!keep_log_) fs::remove(log_file_, error);
  fs::remove(directory_, error);
}

Result WorldProcess::start(const LaunchOptions& options, std::string& endpoint) {
  if (options.startup_timeout <= 0ms || options.stop_timeout < 0ms || options.bind.empty() ||
      options.bind.find('\0') != std::string::npos) {
    return {Status::invalid_argument, "Invalid World startup timeout, stop timeout or bind address"};
  }
  try {
    const auto executable = find_godot(options.godot);
    if (executable.empty()) {
      return {Status::process, "Godot executable not found; set an explicit path or GODOT_BIN"};
    }
    auto sim = options.sim.empty() ? env_path("FLEETSIM_SIM_DIR") : options.sim;
    if (sim.empty()) {
      sim = fs::u8path(FLEETSIM_SOURCE_SIM);
    }
    sim = fs::absolute(sim);
    directory_ = make_directory();
    endpoint_file_ = directory_ / "endpoint";
    keep_log_ = !options.log.empty();
    log_file_ = keep_log_ ? fs::absolute(options.log) : directory_ / "world.log";
    if (keep_log_ && !std::ofstream(log_file_, std::ios::trunc)) {
      return {Status::io, "Cannot write the World log " + log_file_.u8string()};
    }
    const std::vector<fs::path> args = {executable, "--headless", "--path", sim, "--script",
      "res://transport/server.gd", "--", "--bind", fs::u8path(options.bind),
      "--endpoint-file", endpoint_file_, "--accept-timeout", seconds(options.startup_timeout)};
    if (auto result = spawn(executable, args); !result) {
      return result;
    }
    const auto deadline = std::chrono::steady_clock::now() + options.startup_timeout;
    do {
      endpoint = read_text(endpoint_file_);
      if (!endpoint.empty()) {
        return {};
      }
      if (wait(0ms)) {
        return {Status::process, "The World exited before publishing its endpoint:\n" + log()};
      }
      std::this_thread::sleep_for(10ms);
    } while (std::chrono::steady_clock::now() < deadline);
    stop(0ms);
    return {Status::timeout, "The World did not publish its endpoint in time:\n" + log()};
  } catch (const std::exception& error) {
    return {Status::process, error.what()};
  }
}

std::string WorldProcess::log() const {
  return read_text(log_file_);
}

#ifdef _WIN32
Result WorldProcess::spawn(const fs::path& executable, const std::vector<fs::path>& args) {
  std::wstring command;
  for (const auto& arg : args) {
    if (!command.empty()) {
      command += L' ';
    }
    command += quote_argument(arg);
  }
  SECURITY_ATTRIBUTES inheritable{sizeof(inheritable), nullptr, TRUE};
  const Handle log{CreateFileW(log_file_.c_str(), GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE,
    &inheritable, keep_log_ ? CREATE_ALWAYS : CREATE_NEW, FILE_ATTRIBUTE_NORMAL, nullptr)};
  if (log.value == INVALID_HANDLE_VALUE) {
    return windows_error(GetLastError());
  }
  const Handle input{CreateFileW(L"NUL", GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE,
    &inheritable, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr)};
  if (input.value == INVALID_HANDLE_VALUE) {
    return windows_error(GetLastError());
  }
  STARTUPINFOEXW startup{};
  startup.StartupInfo.cb = sizeof(startup);
  startup.StartupInfo.dwFlags = STARTF_USESTDHANDLES;
  startup.StartupInfo.hStdInput = input.value;
  startup.StartupInfo.hStdOutput = log.value;
  startup.StartupInfo.hStdError = log.value;
  SIZE_T size = 0;
  InitializeProcThreadAttributeList(nullptr, 1, 0, &size);
  std::vector<std::max_align_t> memory((size + sizeof(std::max_align_t) - 1) / sizeof(std::max_align_t));
  startup.lpAttributeList = reinterpret_cast<LPPROC_THREAD_ATTRIBUTE_LIST>(memory.data());
  if (!InitializeProcThreadAttributeList(startup.lpAttributeList, 1, 0, &size)) {
    return windows_error(GetLastError());
  }
  const std::unique_ptr<std::remove_pointer_t<LPPROC_THREAD_ATTRIBUTE_LIST>,
    decltype(&DeleteProcThreadAttributeList)> attributes(
    startup.lpAttributeList, DeleteProcThreadAttributeList);
  HANDLE handles[] = {log.value, input.value};
  if (!UpdateProcThreadAttribute(startup.lpAttributeList, 0, PROC_THREAD_ATTRIBUTE_HANDLE_LIST,
      handles, sizeof(handles), nullptr, nullptr)) {
    return windows_error(GetLastError());
  }
  PROCESS_INFORMATION info{};
  if (!CreateProcessW(executable.c_str(), command.data(), nullptr, nullptr, TRUE,
      CREATE_NO_WINDOW | EXTENDED_STARTUPINFO_PRESENT, nullptr, nullptr, &startup.StartupInfo, &info)) {
    return windows_error(GetLastError());
  }
  CloseHandle(info.hThread);
  handle_ = info.hProcess;
  return {};
}

bool WorldProcess::wait(std::chrono::milliseconds timeout) noexcept {
  if (!handle_) {
    return true;
  }
  const auto milliseconds = std::min<int64_t>(timeout.count(), INFINITE - 1);
  if (WaitForSingleObject(handle_, static_cast<DWORD>(milliseconds)) != WAIT_OBJECT_0) {
    return false;
  }
  CloseHandle(handle_);
  handle_ = nullptr;
  return true;
}

void WorldProcess::stop(std::chrono::milliseconds timeout) noexcept {
  if (!wait(timeout)) {
    TerminateProcess(handle_, 1);
    WaitForSingleObject(handle_, INFINITE);
    CloseHandle(handle_);
    handle_ = nullptr;
  }
}
#else
Result WorldProcess::spawn(const fs::path& executable, const std::vector<fs::path>& args) {
  std::vector<char*> argv;
  argv.reserve(args.size() + 1);
  for (const auto& arg : args) {
    argv.push_back(const_cast<char*>(arg.c_str()));
  }
  argv.push_back(nullptr);
  posix_spawn_file_actions_t actions;
  int code = posix_spawn_file_actions_init(&actions);
  if (code != 0) {
    return {Status::process, std::generic_category().message(code)};
  }
  code = posix_spawn_file_actions_addopen(&actions, STDIN_FILENO, "/dev/null", O_RDONLY, 0);
  if (code == 0) {
    code = posix_spawn_file_actions_addopen(&actions, STDOUT_FILENO, log_file_.c_str(),
      keep_log_ ? O_WRONLY | O_CREAT | O_TRUNC : O_WRONLY | O_CREAT | O_EXCL, keep_log_ ? 0644 : 0600);
  }
  if (code == 0) {
    code = posix_spawn_file_actions_adddup2(&actions, STDOUT_FILENO, STDERR_FILENO);
  }
  if (code == 0) {
    pid_t pid;
    code = posix_spawn(&pid, executable.c_str(), &actions, nullptr, argv.data(), environ);
    if (code == 0) {
      pid_ = pid;
    }
  }
  posix_spawn_file_actions_destroy(&actions);
  return code == 0 ? Result{} : Result{Status::process, std::generic_category().message(code)};
}

bool WorldProcess::wait(std::chrono::milliseconds timeout) noexcept {
  if (pid_ < 0) {
    return true;
  }
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  do {
    const auto status = waitpid(pid_, nullptr, WNOHANG);
    if (status == pid_ || (status < 0 && errno == ECHILD)) {
      pid_ = -1;
      return true;
    }
    if (timeout == 0ms) {
      break;
    }
    std::this_thread::sleep_for(10ms);
  } while (std::chrono::steady_clock::now() < deadline);
  return false;
}

void WorldProcess::stop(std::chrono::milliseconds timeout) noexcept {
  if (!wait(timeout)) {
    kill(pid_, SIGKILL);
    while (waitpid(pid_, nullptr, 0) < 0 && errno == EINTR) {}
    pid_ = -1;
  }
}
#endif
}  // namespace fleetsim::core
