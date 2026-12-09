file(READ "${CMAKE_CURRENT_SOURCE_DIR}/../sim/generated/synthetic_ward.json" ward)
string(JSON count LENGTH "${ward}" annotations)
math(EXPR last "${count} - 1")
foreach(index RANGE ${last})
  string(JSON name GET "${ward}" annotations ${index} id)
  if(name STREQUAL "north1_door")
    set(door_index "${index}")
    break()
  endif()
endforeach()
if(NOT name STREQUAL "north1_door")
  message(FATAL_ERROR "The synthetic ward is missing north1_door")
endif()
string(JSON ward SET "${ward}" annotations ${door_index} motion [=[
  {"kind":"single_swing","height":2.1,"thickness":0.04,
  "leaves":[{"hinge":[5.42,2.0],"width":1.16,"closed_yaw":0.0,"swing":1,
  "turn":1.5707963267948966,"open_yaw":1.5707963267948966,"slide_offset":[0,0]}],
  "open_seconds":1.0,"close_seconds":1.0,"default_state":"closed"}
]=])
set(test_ward "${CMAKE_CURRENT_BINARY_DIR}/fixtures/synthetic_ward.json")
file(WRITE "${test_ward}" "${ward}\n")
