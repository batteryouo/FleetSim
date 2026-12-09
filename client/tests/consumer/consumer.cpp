#include <fleetsim/fleetsim.hpp>

int main() {
  fleetsim::Config config("{}");
  config.merge("{\"physics_steps_per_control\":10}");
  return config.text() == "{\"physics_steps_per_control\":10}" ? 0 : 1;
}
