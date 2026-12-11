#include "recording.hpp"
#include "codec.hpp"
#include "recording_formats.hpp"

#include <algorithm>
#include <charconv>
#include <exception>
#include <fstream>
#include <limits>
#include <map>
#include <stdexcept>

namespace fleetsim::core {
namespace fs = std::filesystem;
namespace recording_detail {

bool hides(const Json& configure, const char* field) {
  const auto it = configure.find(field);
  if (it == configure.end() || !it->is_object()) return false;
  const auto observable = it->find("observe");
  return observable == it->end() || (observable->is_boolean() && *observable == false);
}

Json observed_configure(const Json& configure) {
  Json out = configure;
  for (const char* field : {"pedestrians", "obstacles"}) {
    if (hides(configure, field)) out[field]["observe"] = true;
  }
  return out;
}
}  // namespace recording_detail

namespace {
constexpr std::string_view format = "fleetsim-episode";
constexpr int format_version = 3;

void open_write(std::ofstream& file, const fs::path& path, std::ios::openmode mode) {
  file.exceptions(std::ios::failbit | std::ios::badbit);
  try {
    file.open(path, mode);
  } catch (const std::ios_base::failure&) {
    throw std::ios_base::failure("Cannot open " + path.u8string());
  }
}

uint64_t next_episode(const fs::path& directory) {
  uint64_t highest = 0;
  for (const auto& entry : fs::directory_iterator(directory / "episodes")) {
    if (entry.path().extension() != ".msgpack") continue;
    const auto stem = entry.path().stem().u8string();
    if (stem.empty() || !std::all_of(stem.begin(), stem.end(),
        [](char digit) { return digit >= '0' && digit <= '9'; })) continue;
    uint64_t number;
    const auto value = std::from_chars(stem.data(), stem.data() + stem.size(), number);
    if (value.ec != std::errc{} || number == UINT64_MAX) {
      throw std::ios_base::failure("Episode number is out of range: " + stem);
    }
    highest = std::max(highest, number);
  }
  return highest + 1;
}

Json frame_from_reply(const Json& reply, bool scans) {
  Json robots = Json::object();
  for (auto it = reply.at("robots").begin(); it != reply.at("robots").end(); ++it) {
    const auto& robot = it.value();
    auto& row = robots[it.key()] = {{"pose", robot.at("pose")}, {"velocity", robot.at("velocity")},
      {"terminated", robot.at("terminated")}};
    if (scans) row["scan"] = robot.at("scan");
  }
  Json frame = {{"step", reply.at("step")}, {"time", reply.at("time")}, {"robots", std::move(robots)}};
  for (const char* field : {"pedestrians", "obstacles"}) {
    if (reply.contains(field)) frame[field] = reply.at(field);
  }
  frame["doors"] = reply.value("doors", Json::object());
  frame["events"] = reply.at("events");
  return frame;
}

void event(Json& events, const char* kind, const Json& step, const Json& time,
           const Json& robot, Json detail) {
  events.push_back({{"kind", kind}, {"step", step}, {"time", time}, {"robot", robot},
    {"detail", std::move(detail)}});
}

bool incident(const Json& value) {
  const auto& kind = value.at("kind");
  return kind == "collision" || kind == "termination" || kind == "door_blocked" || kind == "mark";
}

// Only complete collision events are indexed; other events stay in their frame unchanged.
bool collision(const Json& event) {
  const auto text = [&](const char* key) { return event.contains(key) && event.at(key).is_string(); };
  return event.is_object() && event.value("type", Json()) == "collision" && text("robot") && text("with") &&
    text("other") && event.contains("time") && event.at("time").is_number();
}

bool same_door(const Json& a, const Json& b) {
  if (a.size() != b.size()) return false;
  for (auto item = a.begin(); item != a.end(); ++item) {
    const auto other = b.find(item.key());
    if (other == b.end() || item.value() != other.value()) return false;
  }
  return true;
}

class Indexer {
public:
  explicit Indexer(Json header) : header_(std::move(header)) {}

  void add(const Json& frame) {
    if (first_) {
      pedestrians_ = frame.contains("pedestrians") ? frame.at("pedestrians").size() : 0;
      first_ = false;
    }
    step_ = frame.at("step");
    time_ = frame.at("time");
    for (const auto& item : frame.at("events")) {
      if (!collision(item)) continue;
      event(events_, "collision", step_, item.at("time"), item.at("robot"),
        {{"with", item.at("with")}, {"other", item.at("other")}});
    }
    const auto& robots = frame.at("robots");
    for (auto robot = robots.begin(); robot != robots.end(); ++robot) {
      if (robot->at("terminated") == true &&
          std::find(terminated_.begin(), terminated_.end(), robot.key()) == terminated_.end()) {
        terminated_.push_back(robot.key());
        event(events_, "termination", step_, time_, robot.key(), Json::object());
      }
    }
    const auto& doors = frame.at("doors");
    for (auto door = doors.begin(); door != doors.end(); ++door) {
      const auto next = door->at("blocked").get<bool>();
      auto& previous = blocked_[door.key()];
      if (next != previous) {
        event(events_, next ? "door_blocked" : "door_unblocked", step_, time_, nullptr,
          {{"door", door.key()}});
      }
      previous = next;
    }
    for (const auto& mark : frame.at("marks")) {
      event(events_, "mark", step_, time_, mark.value("robot", Json(nullptr)),
        {{"label", mark.at("label")}, {"data", mark.at("data")}});
    }
  }

  Json finish(uintmax_t size) {
    const auto& poses = header_.at("poses");
    Json ids = Json::array();
    for (auto it = poses.begin(); it != poses.end(); ++it) ids.push_back(it.key());
    std::stable_sort(events_.begin(), events_.end(), [](const Json& a, const Json& b) {
      const auto& step = a.at("step");
      const auto& other = b.at("step");
      return step != other ? step < other : a.at("time") < b.at("time");
    });
    return {{"format_version", format_version}, {"config", header_.at("config")},
      {"seed", header_.at("seed")}, {"steps", step_}, {"duration_s", time_},
      {"robots", std::move(ids)}, {"terminated", std::move(terminated_)},
      {"pedestrians", pedestrians_}, {"events", std::move(events_)}, {"frames_bytes", size}};
  }

private:
  Json header_;
  Json events_ = Json::array();
  std::vector<std::string> terminated_;
  std::map<std::string, bool> blocked_;
  Json step_;
  Json time_;
  size_t pedestrians_ = 0;
  bool first_ = true;
};
}  // namespace

struct EpisodeRecorder::Impl {
  fs::path directory;
  RecorderOptions options;
  uint64_t next;
  bool attached = false;
  std::string config;
  bool scans = false;
  fs::path path;
  std::ofstream file;
  msgpack::sbuffer payload;
  std::optional<Indexer> indexer;
  Json pending;
  Json doors;
  Result first_failure;

  Impl(fs::path directory_, RecorderOptions options_, uint64_t next_)
    : directory(std::move(directory_)), options(options_), next(next_) {}

  void write(const Json& object) {
    wire::encode(object, payload);
    file.write(payload.data(), static_cast<std::streamsize>(payload.size()));
  }

  void start(const Json& reset) {
    if (next == UINT64_MAX) throw std::ios_base::failure("Episode number is out of range");
    auto number = std::to_string(next++);
    if (number.size() < 6) number.insert(0, 6 - number.size(), '0');
    path = directory / "episodes" / (number + ".msgpack");
    Json header = {{"format", format}, {"format_version", format_version}, {"protocol", wire::version},
      {"config", config}, {"seed", reset.at("seed")}, {"poses", reset.at("poses")}};
    for (const char* field : {"doors", "obstacles"}) {
      if (reset.contains(field)) header[field] = reset.at(field);
    }
    open_write(file, path, std::ios::binary);
    write(header);
    indexer.emplace(std::move(header));
    doors = Json::object();
  }

  void flush() {
    if (pending.is_null()) return;
    write(pending);
    indexer->add(pending);
    pending = nullptr;
  }

  void add(Json frame) {
    flush();
    auto next_doors = std::move(frame.at("doors"));
    auto& diff = frame["doors"] = Json::object();
    for (auto door = next_doors.begin(); door != next_doors.end(); ++door) {
      const auto old = doors.find(door.key());
      if (old == doors.end() || !same_door(*old, *door)) diff[door.key()] = *door;
    }
    doors = std::move(next_doors);
    frame["marks"] = Json::array();
    pending = std::move(frame);
  }

  void finish() {
    if (!file.is_open()) return;
    flush();
    file.close();
    auto index = indexer->finish(fs::file_size(path));
    indexer.reset();
    auto index_path = path;
    if (options.keep == RecordingKeep::incidents &&
        std::none_of(index["events"].begin(), index["events"].end(), incident)) {
      fs::remove(path);
      return;
    }
    std::ofstream output;
    // The reference writes the index in platform text mode.
    open_write(output, index_path.replace_extension(".json"), std::ios::out);
    output << recording_detail::index_json(index);
    output.close();
  }

  // Recording runs after the World has advanced, so every exception becomes the recorder's failure.
  const Result& failure(std::exception_ptr error) {
    file.exceptions(std::ios::goodbit);
    if (file.is_open()) file.close();
    file.clear();
    pending = nullptr;
    indexer.reset();
    config.clear();
    if (first_failure) {
      try {
        std::rethrow_exception(error);
      } catch (const std::system_error& caught) {
        first_failure = {Status::io, caught.what()};
      } catch (const std::exception& caught) {
        first_failure = {Status::internal, caught.what()};
      } catch (...) {
        first_failure = {Status::internal, "Unexpected recording failure"};
      }
    }
    return first_failure;
  }
};

EpisodeRecorder::EpisodeRecorder(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}

EpisodeRecorder::~EpisodeRecorder() {
  try {
    close();
  } catch (...) {
  }
}

Result EpisodeRecorder::open(const fs::path& directory, const RecorderOptions& options,
                             std::shared_ptr<EpisodeRecorder>& out) {
  if (directory.empty() || (options.keep != RecordingKeep::all && options.keep != RecordingKeep::incidents)) {
    return {Status::invalid_argument, "Expected a recording directory and keep mode"};
  }
  try {
    fs::create_directories(directory / "configs");
    fs::create_directories(directory / "episodes");
    out.reset(new EpisodeRecorder(std::make_unique<Impl>(directory, options, next_episode(directory))));
    return {};
  } catch (const std::system_error& error) {
    return {Status::io, error.what()};
  }
}

bool EpisodeRecorder::claim() {
  if (impl_->attached) return false;
  impl_->attached = true;
  return true;
}

void EpisodeRecorder::release() noexcept {
  impl_->attached = false;
  impl_->config.clear();
}

bool EpisodeRecorder::configured() const {
  return !impl_->config.empty();
}

bool EpisodeRecorder::recording() const {
  return impl_->file.is_open();
}

Result EpisodeRecorder::configure(const Json& request, const Json& noise) {
  try {
    impl_->finish();
    auto config = request;
    config["noise"] = noise;
    wire::encode(config, impl_->payload);
    const auto hash = recording_detail::sha256({impl_->payload.data(), impl_->payload.size()});
    const auto id = hash.substr(0, 16);
    const auto path = impl_->directory / "configs" / (id + ".msgpack");
    if (!fs::exists(path)) {
      std::ofstream output;
      open_write(output, path, std::ios::binary);
      try {
        output.write(impl_->payload.data(), static_cast<std::streamsize>(impl_->payload.size()));
        output.close();
      } catch (const std::ios_base::failure&) {
        output.exceptions(std::ios::goodbit);
        if (output.is_open()) output.close();
        std::error_code ignored;
        fs::remove(path, ignored);
        throw;
      }
    } else if (!fs::is_regular_file(path)) {
      throw std::ios_base::failure("Expected a file at " + path.u8string());
    }
    impl_->config = id;
    impl_->scans = impl_->options.include_scans || !noise.is_null();
    return {};
  } catch (...) {
    return impl_->failure(std::current_exception());
  }
}

Result EpisodeRecorder::observe(const Json& request, const Json& reply, bool reset) {
  try {
    if (!reset && !recording()) return {};
    if (reset) {
      impl_->finish();
      impl_->start(request);
    }
    auto frame = frame_from_reply(reply, impl_->scans);
    if (!reset) {
      frame["actions"] = request.at("actions");
      if (request.contains("doors")) frame["door_commands"] = request.at("doors");
    }
    impl_->add(std::move(frame));
    return {};
  } catch (...) {
    return impl_->failure(std::current_exception());
  }
}

Result EpisodeRecorder::mark(std::string_view label, const std::optional<std::string>& robot,
                             const Json& data) {
  if (!status()) return status();
  if (impl_->pending.is_null()) return {Status::invalid_state, "No episode is being recorded"};
  if (!data.is_object()) return {Status::invalid_argument, "Mark data must be a JSON object"};
  Json mark = {{"label", label}, {"data", data}};
  if (robot) mark["robot"] = *robot;
  impl_->pending["marks"].push_back(std::move(mark));
  return {};
}

const Result& EpisodeRecorder::status() const noexcept {
  return impl_->first_failure;
}

Result EpisodeRecorder::close() {
  if (!status()) return status();
  try {
    impl_->finish();
    return {};
  } catch (...) {
    return impl_->failure(std::current_exception());
  }
}
}  // namespace fleetsim::core
