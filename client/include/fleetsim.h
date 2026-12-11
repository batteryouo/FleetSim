#ifndef FLEETSIM_H
#define FLEETSIM_H

#include <stddef.h>
#include <stdint.h>

#if defined(_WIN32)
#if defined(FSIM_BUILD_LIBRARY)
#define FSIM_API __declspec(dllexport)
#else
#define FSIM_API __declspec(dllimport)
#endif
#else
#define FSIM_API __attribute__((visibility("default")))
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define FSIM_API_VERSION 100

typedef struct fsim_world fsim_world;
typedef struct fsim_observation fsim_observation;
typedef struct fsim_map fsim_map;
typedef struct fsim_recorder fsim_recorder;

typedef int32_t fsim_status;
enum {
  FSIM_OK = 0,
  FSIM_INVALID_ARGUMENT = 1,
  FSIM_INVALID_STATE = 2,
  FSIM_STEP_MISMATCH = 3,
  FSIM_UNSUPPORTED = 4,
  FSIM_INTERNAL = 5,
  FSIM_PROTOCOL_VERSION = 6,
  FSIM_MALFORMED = 7,
  FSIM_IO = 8,
  FSIM_TIMEOUT = 9,
  FSIM_PROCESS = 10,
  FSIM_NULL_ARGUMENT = 11
};

enum {
  FSIM_TARGET_DOOR = 1,
  FSIM_DOOR_CLOSED = 0,
  FSIM_DOOR_OPENING = 1,
  FSIM_DOOR_OPEN = 2, /* Also the open command. */
  FSIM_DOOR_CLOSING = 3,
  FSIM_DOOR_CLOSE = 4, /* Close command. */
  FSIM_KEEP_ALL = 0,
  FSIM_KEEP_INCIDENTS = 1
};

FSIM_API uint32_t fsim_api_version(void);
FSIM_API uint32_t fsim_protocol_version(void);
FSIM_API const char* fsim_status_name(fsim_status status); /* Static string. */
FSIM_API const char* fsim_last_error(void); /* Valid until the next failure on this thread. */

typedef struct {
  uint32_t struct_size;
  const char* godot_path;         /* NULL: GODOT_BIN, then PATH */
  const char* sim_path;           /* NULL: FLEETSIM_SIM_DIR, then the source checkout */
  const char* bind;               /* NULL: "127.0.0.1" */
  uint32_t startup_timeout_ms;    /* 0: 60000 */
  uint32_t request_timeout_ms;    /* 0: 60000 */
  uint32_t stop_timeout_ms;       /* 0: 10000 */
  const char* log_path;           /* NULL: a temporary file removed with the World handle */
} fsim_launch_options;

/* Launch and connect return an owned handle on success. Options may be NULL. */
FSIM_API fsim_status fsim_world_launch(const fsim_launch_options* options, fsim_world** world_out);
FSIM_API fsim_status fsim_world_connect(const char* endpoint, uint32_t request_timeout_ms,
                                       fsim_world** world_out);
/* Close ends the episode. Free releases the handle and accepts NULL. */
FSIM_API fsim_status fsim_world_close(fsim_world* world);
FSIM_API void fsim_world_free(fsim_world* world);

FSIM_API fsim_status fsim_world_configure(fsim_world* world, const char* config_json, size_t length);
/* Library-allocated output strings are released with fsim_string_free. */
FSIM_API fsim_status fsim_config_from_files(const char* map_path, const char* robot_spec_path,
                                           const char* noise_path, const char* const* robot_ids,
                                           size_t robot_count, char** config_json_out);
FSIM_API fsim_status fsim_config_merge(const char* config_json, const char* patch_json,
                                      char** config_json_out);
/* The movable entries of an obstacle catalog YAML as a JSON object, for obstacles.catalog. */
FSIM_API fsim_status fsim_config_load_catalog(const char* catalog_path, char** catalog_json_out);
FSIM_API void fsim_string_free(char* text); /* Accepts NULL. */

typedef struct {
  uint32_t struct_size;
  const char* doors_json;
  const char* obstacles_json;
} fsim_reset_options;

typedef struct {
  uint32_t struct_size;
  int32_t target_kind;
  const char* target_id;
  int32_t command;
  const char* params_json;
} fsim_command;

/* The arrays are borrowed for the call. A NULL *observation_out receives an owned handle.
   An existing handle is reused on success. Failures leave it and its contents unchanged. */
FSIM_API fsim_status fsim_world_reset(fsim_world* world, uint64_t seed, const double* poses,
                                     size_t robot_count, const fsim_reset_options* options,
                                     fsim_observation** observation_out);
FSIM_API fsim_status fsim_world_step(fsim_world* world, const double* actions, size_t robot_count,
                                    const fsim_command* commands, size_t command_count,
                                    fsim_observation** observation_out);

typedef struct {
  double angle_min, angle_max, angle_increment, range_min, range_max;
  const double* ranges;
  size_t count;
} fsim_scan;

typedef struct {
  uint32_t struct_size;
  const char* id;
  int32_t active;
  int32_t terminated_this_step;
  double pose[3];
  double velocity[2];
  fsim_scan scan;
  int32_t has_sensed;
  fsim_scan sensed_scan;
  double sensed_pose[3];
  double sensed_velocity[2];
} fsim_robot_view;

/* A string field that the event lacks, that is not a string or that contains NUL is NULL; a missing
   time is NaN. json always holds the whole event; invalid UTF-8 reads as U+FFFD in fields and json. */
typedef struct {
  uint32_t struct_size;
  const char* type;
  const char* robot;
  const char* with;
  const char* other;
  double time;
  const char* json;
} fsim_event_view;

typedef struct {
  uint32_t struct_size;
  const char* id;
  int32_t state;
  double fraction;
  int32_t blocked;
} fsim_door_view;

typedef struct {
  uint32_t struct_size;
  const char* id;
  const char* type;
  double pose[3];
} fsim_obstacle_view;

/* Views and their pointers borrow from the observation until reuse or free. */
FSIM_API uint64_t fsim_observation_seed(const fsim_observation* observation);
FSIM_API uint64_t fsim_observation_step(const fsim_observation* observation);
FSIM_API double fsim_observation_time(const fsim_observation* observation);
FSIM_API size_t fsim_observation_robot_count(const fsim_observation* observation);
FSIM_API fsim_status fsim_observation_robot(const fsim_observation* observation, size_t index,
                                           fsim_robot_view* view);
FSIM_API size_t fsim_observation_event_count(const fsim_observation* observation);
FSIM_API fsim_status fsim_observation_event(const fsim_observation* observation, size_t index,
                                           fsim_event_view* view);
FSIM_API size_t fsim_observation_door_count(const fsim_observation* observation);
FSIM_API fsim_status fsim_observation_door(const fsim_observation* observation, size_t index,
                                          fsim_door_view* view);
FSIM_API size_t fsim_observation_obstacle_count(const fsim_observation* observation);
FSIM_API fsim_status fsim_observation_obstacle(const fsim_observation* observation, size_t index,
                                              fsim_obstacle_view* view);
/* Any output may be NULL. Count zero gives NULL arrays. */
FSIM_API size_t fsim_observation_pedestrians(const fsim_observation* observation,
                                            const double** poses, const double** velocities,
                                            const double** legs);
FSIM_API const char* fsim_observation_pedestrian_id(const fsim_observation* observation, size_t index);
FSIM_API void fsim_observation_free(fsim_observation* observation); /* Accepts NULL. */

/* Annotation kinds; FSIM_ANNOTATION_ALL selects every kind in compiled order. */
#define FSIM_ANNOTATION_ALL 0
#define FSIM_ANNOTATION_POINT 1
#define FSIM_ANNOTATION_DOOR 2
#define FSIM_ANNOTATION_ZONE 3
#define FSIM_ANNOTATION_OTHER 4 /* A kind this library version does not know. */

typedef struct {
  uint32_t struct_size;
  const char* id;
  int32_t kind;
  const char* label;              /* Points and zones; NULL otherwise. */
  const char* room;               /* Doors with a room; NULL otherwise. */
  double center[2];               /* The point of a point; the center of a door or zone. */
  double size[2];                 /* Zones; 0 otherwise. */
  double yaw;                     /* Doors and zones; 0 otherwise. */
  double width;                   /* Doors; 0 otherwise. */
  int32_t has_nav_point;          /* Points and doors. */
  double nav_point[2];
  int32_t has_motion;             /* Doors with moving leaves; doors without them are always open. */
  const char* json;               /* The whole annotation as JSON, including door motion. */
} fsim_annotation_view;

typedef struct {
  uint32_t struct_size;
  const char* id;
  double center[2];
  double size[2];
  double yaw;
  double z_min, z_max;
  const char* kind;               /* Obstacle kind for obstacle primitives; NULL for walls. */
  int32_t lidar_transparent;
  const char* json;               /* The whole primitive as JSON. */
} fsim_primitive_view;

/* Compiled map JSON, version 1 or 2, in REP-103 metres and radians. A map handle is immutable and
   may be read from several threads at once. Views and their strings borrow from it until it is freed. */
FSIM_API fsim_status fsim_map_load(const char* path, fsim_map** map_out);
/* A new owned handle for the map of the last successful configure. It stays valid after a later
   configure and after the World is freed. */
FSIM_API fsim_status fsim_world_map(const fsim_world* world, fsim_map** map_out);
FSIM_API void fsim_map_free(fsim_map* map); /* Accepts NULL. */
FSIM_API const char* fsim_map_id(const fsim_map* map);
FSIM_API uint32_t fsim_map_version(const fsim_map* map);
/* Indices count only the selected kind. Unknown IDs give FSIM_INVALID_ARGUMENT. */
FSIM_API size_t fsim_map_annotation_count(const fsim_map* map, int32_t kind);
FSIM_API fsim_status fsim_map_annotation(const fsim_map* map, int32_t kind, size_t index,
                                        fsim_annotation_view* view);
FSIM_API fsim_status fsim_map_find(const fsim_map* map, const char* id, fsim_annotation_view* view);
FSIM_API size_t fsim_map_primitive_count(const fsim_map* map);
FSIM_API fsim_status fsim_map_primitive(const fsim_map* map, size_t index, fsim_primitive_view* view);
FSIM_API fsim_status fsim_map_find_primitive(const fsim_map* map, const char* id, fsim_primitive_view* view);

typedef struct {
  uint32_t struct_size;
  int32_t keep;
  int32_t include_scans;
} fsim_recorder_options;

/* Open returns an owned handle. An attached World holds its own reference. */
FSIM_API fsim_status fsim_recorder_open(const char* directory, const fsim_recorder_options* options,
                                       fsim_recorder** recorder_out);
FSIM_API fsim_status fsim_world_attach_recorder(fsim_world* world, fsim_recorder* recorder);
FSIM_API fsim_status fsim_recorder_mark(fsim_recorder* recorder, const char* label,
                                      const char* robot_id, const char* data_json);
/* message_out may be NULL. The returned text borrows from the recorder. */
FSIM_API fsim_status fsim_recorder_status(const fsim_recorder* recorder, const char** message_out);
FSIM_API fsim_status fsim_recorder_close(fsim_recorder* recorder);
FSIM_API void fsim_recorder_free(fsim_recorder* recorder); /* Accepts NULL. */

#ifdef __cplusplus
}
#endif
#endif
