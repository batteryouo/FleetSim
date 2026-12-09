#include <fleetsim.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(test) do { \
  if (!(test)) { fprintf(stderr, "line %d: %s: %s\n", __LINE__, #test, fsim_last_error()); goto cleanup; } \
} while (0)
#define OK(call) CHECK((call) == FSIM_OK)

static int same_text(const char* a, const char* b) {
  return a == b || (a && b && strcmp(a, b) == 0);
}

static int same_numbers(const double* a, const double* b, size_t count) {
  return memcmp(a, b, count * sizeof(double)) == 0;
}

/* Compares every view of two maps, numbers by bits. */
static int same_maps(const fsim_map* a, const fsim_map* b) {
  fsim_annotation_view x, y;
  fsim_primitive_view p, q;
  int32_t kind;
  size_t i;
  x.struct_size = y.struct_size = sizeof(x);
  p.struct_size = q.struct_size = sizeof(p);
  if (!same_text(fsim_map_id(a), fsim_map_id(b)) || fsim_map_version(a) != fsim_map_version(b)) return 0;
  for (kind = FSIM_ANNOTATION_ALL; kind <= FSIM_ANNOTATION_OTHER; ++kind) {
    if (fsim_map_annotation_count(a, kind) != fsim_map_annotation_count(b, kind)) return 0;
  }
  for (i = 0; i < fsim_map_annotation_count(a, FSIM_ANNOTATION_ALL); ++i) {
    if (fsim_map_annotation(a, FSIM_ANNOTATION_ALL, i, &x) != FSIM_OK ||
        fsim_map_annotation(b, FSIM_ANNOTATION_ALL, i, &y) != FSIM_OK) return 0;
    if (!same_text(x.id, y.id) || x.kind != y.kind || !same_text(x.label, y.label) ||
        !same_text(x.room, y.room) || !same_numbers(x.center, y.center, 2) ||
        !same_numbers(x.size, y.size, 2) || !same_numbers(&x.yaw, &y.yaw, 1) ||
        !same_numbers(&x.width, &y.width, 1) || x.has_nav_point != y.has_nav_point ||
        !same_numbers(x.nav_point, y.nav_point, 2) || x.has_motion != y.has_motion ||
        !same_text(x.json, y.json)) return 0;
  }
  if (fsim_map_primitive_count(a) != fsim_map_primitive_count(b)) return 0;
  for (i = 0; i < fsim_map_primitive_count(a); ++i) {
    if (fsim_map_primitive(a, i, &p) != FSIM_OK || fsim_map_primitive(b, i, &q) != FSIM_OK) return 0;
    if (!same_text(p.id, q.id) || !same_numbers(p.center, q.center, 2) || !same_numbers(p.size, q.size, 2) ||
        !same_numbers(&p.yaw, &q.yaw, 1) || !same_numbers(&p.z_min, &q.z_min, 1) ||
        !same_numbers(&p.z_max, &q.z_max, 1) || !same_text(p.kind, q.kind) ||
        p.lidar_transparent != q.lidar_transparent || !same_text(p.json, q.json)) return 0;
  }
  return 1;
}

static int door_motion(const fsim_map* map) {
  fsim_annotation_view view;
  view.struct_size = sizeof(view);
  return fsim_map_find(map, "north1_door", &view) == FSIM_OK ? view.has_motion : -1;
}

static fsim_status configure(fsim_world* world, const char* map, const char* spec) {
  const char* ids[] = {"r"};
  char* config = NULL;
  fsim_status status = fsim_config_from_files(map, spec, NULL, ids, 1, &config);
  if (status == FSIM_OK) status = fsim_world_configure(world, config, strlen(config));
  fsim_string_free(config);
  return status;
}

/* Usage: fleetsim_map_world_test MOTION_WARD WARD OTHER_FRAME_WARD SPEC. The first ward has motion on
   north1_door, the second has none, and the World rejects the third. */
int main(int argc, char** argv) {
  fsim_world* world = NULL;
  fsim_map *motion = NULL, *ward = NULL, *first = NULL, *second = NULL, *third = NULL, *closed = NULL;
  int result = 1;

  if (!getenv("GODOT_BIN") || !*getenv("GODOT_BIN")) {
    puts("Set GODOT_BIN to run the World map test");
    return 77;
  }
  if (argc != 5) return 2;
  OK(fsim_map_load(argv[1], &motion));
  OK(fsim_map_load(argv[2], &ward));
  CHECK(door_motion(motion) == 1 && door_motion(ward) == 0);
  OK(fsim_world_launch(NULL, &world));
  CHECK(fsim_world_map(world, &first) == FSIM_INVALID_STATE && first == NULL);
  OK(configure(world, argv[1], argv[4]));
  OK(fsim_world_map(world, &first));
  CHECK(same_maps(first, motion));
  OK(configure(world, argv[2], argv[4]));
  OK(fsim_world_map(world, &second));
  CHECK(same_maps(second, ward) && door_motion(second) == 0);
  CHECK(same_maps(first, motion) && door_motion(first) == 1);
  CHECK(configure(world, argv[3], argv[4]) == FSIM_INVALID_ARGUMENT && strstr(fsim_last_error(), "REP-103"));
  OK(fsim_world_map(world, &third));
  CHECK(same_maps(third, ward));
  OK(configure(world, argv[1], argv[4]));
  OK(fsim_world_close(world));
  CHECK(fsim_world_map(world, &closed) == FSIM_IO && closed == NULL);
  fsim_world_free(world);
  world = NULL;
  CHECK(same_maps(first, motion) && same_maps(second, ward) && same_maps(third, ward));
  result = 0;

cleanup:
  fsim_world_free(world);
  fsim_map_free(motion);
  fsim_map_free(ward);
  fsim_map_free(first);
  fsim_map_free(second);
  fsim_map_free(third);
  fsim_map_free(closed);
  return result;
}
