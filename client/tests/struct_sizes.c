#include <fleetsim.h>

#include <stdio.h>

/* Prints the public struct sizes as JSON so bindings can check their declarations. */
int main(void) {
  printf("{\"fsim_launch_options\":%u,\"fsim_reset_options\":%u,\"fsim_command\":%u,"
    "\"fsim_scan\":%u,\"fsim_robot_view\":%u,\"fsim_event_view\":%u,\"fsim_door_view\":%u,"
    "\"fsim_obstacle_view\":%u,\"fsim_annotation_view\":%u,\"fsim_primitive_view\":%u,"
    "\"fsim_recorder_options\":%u}\n",
    (unsigned)sizeof(fsim_launch_options), (unsigned)sizeof(fsim_reset_options),
    (unsigned)sizeof(fsim_command), (unsigned)sizeof(fsim_scan), (unsigned)sizeof(fsim_robot_view),
    (unsigned)sizeof(fsim_event_view), (unsigned)sizeof(fsim_door_view),
    (unsigned)sizeof(fsim_obstacle_view), (unsigned)sizeof(fsim_annotation_view),
    (unsigned)sizeof(fsim_primitive_view), (unsigned)sizeof(fsim_recorder_options));
  return 0;
}
