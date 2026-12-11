#pragma once

#include <fleetsim.h>
#include <fleetsim/core.hpp>

struct fsim_world {
  std::unique_ptr<fleetsim::core::World> value;
  std::vector<double> inputs;
  std::vector<fleetsim::core::Command> commands;
};

struct fsim_recorder {
  std::shared_ptr<fleetsim::core::EpisodeRecorder> value;
};

struct fsim_map {
  std::shared_ptr<const fleetsim::core::Map> value;
};

struct ObservationSlot {
  struct Event {
    std::optional<std::string> type, robot, with, other;
    std::string json;
    double time;
  };

  fleetsim::core::Observation value;
  std::vector<Event> events;
  std::vector<double> poses, velocities, legs;
};

struct fsim_observation {
  // Stage fallible conversions before publishing borrowed views.
  ObservationSlot current;
  ObservationSlot pending;
};
