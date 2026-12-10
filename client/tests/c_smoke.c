#include <fleetsim.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(test) do { \
  if (!(test)) { fprintf(stderr, "%s: %s\n", #test, fsim_last_error()); goto cleanup; } \
} while (0)
#define OK(call) CHECK((call) == FSIM_OK)

#define LOG_PATH "c_smoke_world.log"

static int log_mentions_godot(void) {
  char text[4096] = {0};
  FILE* file = fopen(LOG_PATH, "rb");
  size_t size;
  if (!file) return 0;
  size = fread(text, 1, sizeof(text) - 1, file);
  fclose(file);
  return size > 0 && strstr(text, "Godot") != NULL;
}

int main(int argc, char** argv) {
  const char* ids[] = {"r"};
  const double pose[] = {6.0, 0.8, 1.5707963267948966};
  const double stop[] = {0.0, 0.0}, drive[] = {1.0, 0.0};
  const char patch[] =
    "{\"pedestrians\":{\"count\":1,\"spawn_regions\":[\"spawn\"],\"goals\":[\"utility\"],\"observe\":true},"
    "\"obstacles\":{\"catalog\":{\"crate\":{\"lidar_transparent\":false,\"parts\":[{\"center\":[0,0],"
    "\"size\":[0.3,0.3],\"yaw\":0,\"z_min\":0,\"z_max\":0.5,\"estimated\":true}]}},"
    "\"placements\":[{\"type\":\"crate\",\"count\":1,\"regions\":[\"spawn\"]}],\"observe\":true}}";
  const fsim_reset_options reset = {sizeof(reset), "{\"north1_door\":\"closed\"}",
    "{\"crate_0\":[9,-0.3,0]}"};
  fsim_command command = {sizeof(command), FSIM_TARGET_DOOR, "north1_door", FSIM_DOOR_OPEN, NULL};
  const fsim_launch_options logged = {sizeof(logged), NULL, NULL, NULL, 0, 0, 0, LOG_PATH};
  const fsim_launch_options unwritable = {sizeof(unwritable), NULL, NULL, NULL, 0, 0, 0,
    "no-such-directory-for-c-smoke/world.log"};
  fsim_world* world = NULL;
  fsim_recorder* recorder = NULL;
  fsim_observation* obs = NULL;
  char* original = NULL;
  char* config = NULL;
  const double *poses = NULL, *velocities = NULL, *legs = NULL;
  fsim_robot_view robot = {0};
  fsim_event_view event = {0};
  fsim_door_view door = {0};
  fsim_obstacle_view obstacle = {0};
  int result = 1;
  int i;

  if (!getenv("GODOT_BIN") || !*getenv("GODOT_BIN")) {
    puts("Set GODOT_BIN to run the C World test");
    return 77;
  }
  if (argc != 5) return 2;
  CHECK(fsim_world_launch(&unwritable, &world) == FSIM_IO && !world);
  remove(LOG_PATH);
  OK(fsim_world_launch(&logged, &world));
  OK(fsim_config_from_files(argv[1], argv[2], argv[3], ids, 1, &original));
  OK(fsim_config_merge(original, patch, &config));
  OK(fsim_recorder_open(argv[4], NULL, &recorder));
  OK(fsim_world_attach_recorder(world, recorder));
  OK(fsim_world_configure(world, config, strlen(config)));
  OK(fsim_world_reset(world, 11, pose, 1, &reset, &obs));
  CHECK(fsim_observation_seed(obs) == 11 && fsim_observation_time(obs) == 0.0);
  CHECK(fsim_observation_robot_count(obs) == 1 && fsim_observation_door_count(obs) == 1);
  CHECK(fsim_observation_obstacle_count(obs) == 1);
  CHECK(fsim_observation_pedestrians(obs, &poses, &velocities, &legs) == 1 && poses && velocities && legs);
  CHECK(strcmp(fsim_observation_pedestrian_id(obs, 0), "pedestrian_0") == 0);
  robot.struct_size = sizeof(robot);
  door.struct_size = sizeof(door);
  obstacle.struct_size = sizeof(obstacle);
  event.struct_size = sizeof(event);
  OK(fsim_observation_robot(obs, 0, &robot));
  CHECK(robot.active && robot.has_sensed && robot.scan.count == 400 && robot.sensed_scan.count == 400);
  OK(fsim_observation_door(obs, 0, &door));
  CHECK(door.state == FSIM_DOOR_CLOSED);
  OK(fsim_observation_obstacle(obs, 0, &obstacle));
  CHECK(strcmp(obstacle.id, "crate_0") == 0 && strcmp(obstacle.type, "crate") == 0);
  CHECK(fsim_world_step(world, stop, 0, NULL, 0, &obs) == FSIM_INVALID_ARGUMENT);
  CHECK(strstr(fsim_last_error(), "configured robot") && fsim_observation_step(obs) == 0);
  OK(fsim_world_step(world, stop, 1, &command, 1, &obs));
  OK(fsim_observation_door(obs, 0, &door));
  CHECK(door.state == FSIM_DOOR_OPENING);
  OK(fsim_recorder_mark(recorder, "C99 step", "r", "{\"note\":\"recorded\"}"));
  OK(fsim_recorder_status(recorder, NULL));
  fsim_recorder_free(recorder);
  recorder = NULL;
  command.command = FSIM_DOOR_CLOSE;
  OK(fsim_world_step(world, stop, 1, &command, 1, &obs));
  for (i = 0; i < 30 && fsim_observation_event_count(obs) == 0; ++i) {
    OK(fsim_world_step(world, drive, 1, NULL, 0, &obs));
  }
  CHECK(fsim_observation_event_count(obs) == 1);
  OK(fsim_observation_event(obs, 0, &event));
  CHECK(strcmp(event.type, "collision") == 0 && strcmp(event.robot, "r") == 0 &&
    strcmp(event.with, "door") == 0 && strcmp(event.other, "north1_door") == 0 &&
    event.json && strstr(event.json, "collision") && event.time > 0.0);
  OK(fsim_world_close(world));
  CHECK(fsim_world_close(world) == FSIM_IO);
  fsim_world_free(world);
  world = NULL;
  CHECK(log_mentions_godot());
  OK(fsim_observation_robot(obs, 0, &robot));
  CHECK(!robot.active && robot.terminated_this_step && strcmp(robot.id, "r") == 0 && robot.scan.ranges);
  result = 0;

cleanup:
  fsim_world_free(world);
  fsim_recorder_free(recorder);
  fsim_observation_free(obs);
  fsim_string_free(original);
  fsim_string_free(config);
  return result;
}
