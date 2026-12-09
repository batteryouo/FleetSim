#include <fleetsim.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(test) do { \
  if (!(test)) { fprintf(stderr, "line %d: %s: %s\n", __LINE__, #test, fsim_last_error()); goto cleanup; } \
} while (0)
#define OK(call) CHECK((call) == FSIM_OK)

/* Lists the points, doors and zones of a compiled map without a World. Usage:
   fleetsim_map_c_test MAP ID POINTS DOORS ZONES PRIMITIVES */
int main(int argc, char** argv) {
  static const int32_t kinds[] = {FSIM_ANNOTATION_POINT, FSIM_ANNOTATION_DOOR, FSIM_ANNOTATION_ZONE};
  static const char* names[] = {"point", "door", "zone"};
  fsim_map* map = NULL;
  fsim_annotation_view view, found;
  fsim_primitive_view box, found_box;
  size_t expected, total = 0, k, i;
  int result = 1;

  if (argc != 7) return 2;
  view.struct_size = found.struct_size = sizeof(view);
  box.struct_size = found_box.struct_size = sizeof(box);
  OK(fsim_map_load(argv[1], &map));
  CHECK(strcmp(fsim_map_id(map), argv[2]) == 0 && fsim_map_version(map) == 2);
  for (k = 0; k < 3; ++k) {
    expected = strtoul(argv[3 + k], NULL, 10);
    CHECK(fsim_map_annotation_count(map, kinds[k]) == expected);
    total += expected;
    for (i = 0; i < expected; ++i) {
      OK(fsim_map_annotation(map, kinds[k], i, &view));
      OK(fsim_map_find(map, view.id, &found));
      CHECK(view.kind == kinds[k] && found.kind == kinds[k] && found.json == view.json && view.json);
      CHECK((view.label != NULL) == (kinds[k] != FSIM_ANNOTATION_DOOR));
      CHECK((view.room != NULL) == (kinds[k] == FSIM_ANNOTATION_DOOR));
      CHECK(view.has_nav_point == (kinds[k] != FSIM_ANNOTATION_ZONE));
      CHECK(kinds[k] != FSIM_ANNOTATION_DOOR || view.width > 0.0);
      CHECK(kinds[k] != FSIM_ANNOTATION_ZONE || (view.size[0] > 0.0 && view.size[1] > 0.0));
      printf("%s %s at (%g, %g)", names[k], view.id, view.center[0], view.center[1]);
      if (view.has_nav_point) printf(", navigation goal (%g, %g)", view.nav_point[0], view.nav_point[1]);
      if (view.room) printf(", room %s", view.room);
      if (view.label) printf(", label \"%s\"", view.label);
      printf("\n");
    }
  }
  CHECK(fsim_map_annotation_count(map, FSIM_ANNOTATION_ALL) == total);
  CHECK(fsim_map_annotation_count(map, FSIM_ANNOTATION_OTHER) == 0);
  expected = strtoul(argv[6], NULL, 10);
  CHECK(fsim_map_primitive_count(map) == expected);
  for (i = 0; i < expected; ++i) {
    OK(fsim_map_primitive(map, i, &box));
    OK(fsim_map_find_primitive(map, box.id, &found_box));
    CHECK(found_box.json == box.json && box.z_max > box.z_min && box.size[0] > 0.0 && box.size[1] > 0.0);
  }
  CHECK(fsim_map_find(map, "missing_annotation", &found) == FSIM_INVALID_ARGUMENT);
  CHECK(fsim_map_find_primitive(map, "missing_primitive", &found_box) == FSIM_INVALID_ARGUMENT);
  printf("%u annotations and %u primitives\n", (unsigned)total, (unsigned)expected);
  result = 0;

cleanup:
  fsim_map_free(map);
  return result;
}
