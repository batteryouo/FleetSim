cmake_minimum_required(VERSION 3.25)
project(FleetSimClient LANGUAGES C CXX)
include(FetchContent)
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
option(FLEETSIM_BUILD_TESTS "Build the client test programs" ON)

# libzmq's project still declares a pre-3.5 policy version.
if(CMAKE_VERSION VERSION_GREATER_EQUAL 4 AND NOT DEFINED CMAKE_POLICY_VERSION_MINIMUM)
  set(CMAKE_POLICY_VERSION_MINIMUM 3.5)
endif()
set(BUILD_SHARED OFF CACHE INTERNAL "")
set(BUILD_STATIC ON CACHE INTERNAL "")
set(ENABLE_CURVE OFF CACHE INTERNAL "")
set(WITH_LIBSODIUM OFF CACHE INTERNAL "")
set(ENABLE_DRAFTS OFF CACHE INTERNAL "")
set(ENABLE_WS OFF CACHE INTERNAL "")
set(WITH_LIBBSD OFF CACHE INTERNAL "")
set(WITH_DOCS OFF CACHE INTERNAL "")
set(WITH_DOC OFF CACHE INTERNAL "")
set(WITH_PERF_TOOL OFF CACHE INTERNAL "")
set(BUILD_TESTS OFF CACHE INTERNAL "")
set(ZMQ_BUILD_TESTS OFF CACHE INTERNAL "")
set(ENABLE_CPACK OFF CACHE INTERNAL "")
if(MINGW)
  # libzmq 4.3.5 assumes POSIX headers for IPC on non-MSVC builds.
  set(ZMQ_HAVE_IPC OFF CACHE INTERNAL "")
endif()
FetchContent_Declare(libzmq
  URL https://github.com/zeromq/libzmq/releases/download/v4.3.5/zeromq-4.3.5.tar.gz
  URL_HASH SHA256=6653ef5910f17954861fe72332e68b03ca6e4d9c7160eb3a8de5a5a913bfab43
  DOWNLOAD_EXTRACT_TIMESTAMP FALSE
)
FetchContent_Declare(msgpack_cxx
  URL https://codeload.github.com/msgpack/msgpack-c/tar.gz/919908742b4fdbc575e77fe1a8657e70c9573c44
  URL_HASH SHA256=d05fb365d0546323af9748f1f85ab7ff9ef80c103bc052594401ece410018589
  DOWNLOAD_EXTRACT_TIMESTAMP FALSE
  SOURCE_SUBDIR include
)
FetchContent_Declare(nlohmann_json
  URL https://github.com/nlohmann/json/releases/download/v3.11.3/json.hpp
  URL_HASH SHA256=9bea4c8066ef4a1c206b2be5a36302f8926f7fdc6087af5d20b417d0cf103ea6
  DOWNLOAD_NO_EXTRACT TRUE
  DOWNLOAD_NAME json.hpp
  SOURCE_DIR "${CMAKE_BINARY_DIR}/_deps/nlohmann-include/nlohmann"
)
set(YAML_BUILD_SHARED_LIBS OFF CACHE INTERNAL "")
set(YAML_CPP_BUILD_TESTS OFF CACHE INTERNAL "")
set(YAML_CPP_BUILD_TOOLS OFF CACHE INTERNAL "")
set(YAML_CPP_BUILD_CONTRIB OFF CACHE INTERNAL "")
set(YAML_CPP_INSTALL OFF CACHE INTERNAL "")
FetchContent_Declare(yaml_cpp
  URL https://github.com/jbeder/yaml-cpp/archive/refs/tags/0.8.0.tar.gz
  URL_HASH SHA256=fbe74bbdcee21d656715688706da3c8becfd946d92cd44705cc6098bb23b3a16
  DOWNLOAD_EXTRACT_TIMESTAMP FALSE
)
FetchContent_Declare(ryu
  URL https://codeload.github.com/ulfjack/ryu/tar.gz/refs/tags/v2.0
  URL_HASH SHA256=a362882dca2b692810aa1508b4fa16572590babd3db394442fb77c89bc1ce9b7
  DOWNLOAD_EXTRACT_TIMESTAMP FALSE
  SOURCE_SUBDIR ryu
)
FetchContent_MakeAvailable(libzmq msgpack_cxx nlohmann_json ryu)
set_property(DIRECTORY "${libzmq_SOURCE_DIR}" PROPERTY EXCLUDE_FROM_ALL TRUE)
block()
  # Scope the old-minimum-version diagnostic to the pinned yaml-cpp subproject.
  if(DEFINED CACHE{CMAKE_WARN_DEPRECATED})
    set(saved_deprecation_warnings "$CACHE{CMAKE_WARN_DEPRECATED}")
  endif()
  set(CMAKE_WARN_DEPRECATED OFF CACHE BOOL "Warn about CMake deprecations" FORCE)
  FetchContent_MakeAvailable(yaml_cpp)
  if(DEFINED saved_deprecation_warnings)
    set(CMAKE_WARN_DEPRECATED "${saved_deprecation_warnings}" CACHE BOOL "Warn about CMake deprecations" FORCE)
  else()
    unset(CMAKE_WARN_DEPRECATED CACHE)
  endif()
endblock()

add_library(fleetsim_ryu STATIC "${ryu_SOURCE_DIR}/ryu/d2s.c")
target_include_directories(fleetsim_ryu SYSTEM PUBLIC "${ryu_SOURCE_DIR}")

add_library(fleetsim_core STATIC
  src/codec.cpp
  src/map.cpp
  src/noise.cpp
  src/process.cpp
  src/recording.cpp
  src/recording_formats.cpp
  src/transport.cpp
  src/world.cpp
  src/yaml.cpp
)
target_include_directories(fleetsim_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_include_directories(fleetsim_core SYSTEM PUBLIC "${nlohmann_json_SOURCE_DIR}/..")
target_include_directories(fleetsim_core SYSTEM PRIVATE "${libzmq_SOURCE_DIR}/include")
target_include_directories(fleetsim_core SYSTEM PRIVATE "${msgpack_cxx_SOURCE_DIR}/include")
target_compile_definitions(fleetsim_core PRIVATE
  MSGPACK_NO_BOOST
  FLEETSIM_SOURCE_SIM="${CMAKE_CURRENT_SOURCE_DIR}/../sim"
)
find_package(Threads REQUIRED)
target_link_libraries(fleetsim_core PRIVATE libzmq-static yaml-cpp::yaml-cpp fleetsim_ryu Threads::Threads)
if(MINGW)
  target_compile_definitions(fleetsim_core PRIVATE ZMQ_STATIC)
endif()

add_library(fleetsim SHARED src/abi/abi.cpp)
add_library(fleetsim::fleetsim ALIAS fleetsim)
target_link_libraries(fleetsim PRIVATE fleetsim_core)
target_compile_definitions(fleetsim PRIVATE FSIM_BUILD_LIBRARY)
target_include_directories(fleetsim PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>"
)
set_target_properties(fleetsim PROPERTIES
  VERSION 0.1.0 SOVERSION 0.1 CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN ON
)
if(WIN32)
  set_target_properties(fleetsim PROPERTIES PREFIX "")
  if(MINGW)
    target_link_options(fleetsim PRIVATE -static -static-libgcc -static-libstdc++)
  endif()
elseif(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  target_link_options(fleetsim PRIVATE "LINKER:--exclude-libs,ALL"
    "LINKER:--version-script,${CMAKE_CURRENT_SOURCE_DIR}/src/abi/exports.map")
  set_property(TARGET fleetsim APPEND PROPERTY LINK_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/src/abi/exports.map")
endif()

set(package_directory "${CMAKE_INSTALL_LIBDIR}/cmake/fleetsim")
configure_package_config_file(cmake/fleetsim-config.cmake.in
  "${CMAKE_CURRENT_BINARY_DIR}/fleetsim-config.cmake"
  INSTALL_DESTINATION "${package_directory}")
write_basic_package_version_file("${CMAKE_CURRENT_BINARY_DIR}/fleetsim-config-version.cmake"
  VERSION 0.1.0 COMPATIBILITY SameMinorVersion)
install(TARGETS fleetsim EXPORT fleetsim-targets)
install(FILES include/fleetsim.h DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}")
install(FILES include/fleetsim/fleetsim.hpp DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/fleetsim")
install(EXPORT fleetsim-targets NAMESPACE fleetsim:: DESTINATION "${package_directory}")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/fleetsim-config.cmake"
  "${CMAKE_CURRENT_BINARY_DIR}/fleetsim-config-version.cmake" DESTINATION "${package_directory}")
# The Python wheel takes only the shared library, under the name the package loads.
if(WIN32)
  install(FILES "$<TARGET_FILE:fleetsim>" DESTINATION fleetsim COMPONENT python EXCLUDE_FROM_ALL)
else()
  install(FILES "$<TARGET_FILE:fleetsim>" DESTINATION fleetsim RENAME libfleetsim.so.0.1
    COMPONENT python EXCLUDE_FROM_ALL)
endif()

foreach(target IN ITEMS fleetsim fleetsim_core)
  target_compile_features(${target} PRIVATE cxx_std_17)
  set_target_properties(${target} PROPERTIES CXX_EXTENSIONS OFF)
  if(MSVC)
    target_compile_options(${target} PRIVATE /W4 /fp:strict)
  else()
    target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic -fno-fast-math -ffp-contract=off)
  endif()
endforeach()

if(NOT FLEETSIM_BUILD_TESTS)
  return()
endif()

add_executable(fleetsim_core_run tests/run.cpp)
add_executable(fleetsim_core_test tests/core_test.cpp)
add_executable(fleetsim_phase2_test tests/phase2_test.cpp)
foreach(target IN ITEMS fleetsim_core_run fleetsim_core_test fleetsim_phase2_test)
  target_link_libraries(${target} PRIVATE fleetsim_core Threads::Threads)
  target_include_directories(${target} PRIVATE src)
  target_include_directories(${target} SYSTEM PRIVATE "${msgpack_cxx_SOURCE_DIR}/include")
  target_compile_definitions(${target} PRIVATE MSGPACK_NO_BOOST)
endforeach()

foreach(target IN ITEMS fleetsim_core_run fleetsim_core_test fleetsim_phase2_test)
  target_compile_features(${target} PRIVATE cxx_std_17)
  set_target_properties(${target} PROPERTIES CXX_EXTENSIONS OFF)
  if(MSVC)
    target_compile_options(${target} PRIVATE /W4 /fp:strict)
  else()
    target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic -fno-fast-math -ffp-contract=off)
  endif()
endforeach()

enable_testing()
add_test(NAME core_codec COMMAND fleetsim_core_test codec)
add_test(NAME core_startup COMMAND fleetsim_core_test startup)
add_test(NAME core_close COMMAND fleetsim_core_test close)
add_test(NAME core_noise_streams COMMAND fleetsim_phase2_test streams)
add_test(NAME core_noise_quantization COMMAND fleetsim_phase2_test quantization)
add_test(NAME core_noise_validation COMMAND fleetsim_phase2_test validation)
add_test(NAME core_recording_formats COMMAND fleetsim_phase2_test formats)

add_executable(fleetsim_abi_run tests/abi_run.cpp)
target_include_directories(fleetsim_abi_run SYSTEM PRIVATE "${nlohmann_json_SOURCE_DIR}/..")
add_executable(fleetsim_abi_test tests/abi_test.cpp)
target_include_directories(fleetsim_abi_test PRIVATE src)
target_include_directories(fleetsim_abi_test SYSTEM PRIVATE "${nlohmann_json_SOURCE_DIR}/..")
target_link_libraries(fleetsim_abi_test PRIVATE Threads::Threads)
add_executable(fleetsim_cpp_test tests/cpp_test.cpp)
target_link_libraries(fleetsim_cpp_test PRIVATE Threads::Threads)
add_executable(fleetsim_map_dump tests/map_dump.cpp)
target_include_directories(fleetsim_map_dump SYSTEM PRIVATE "${nlohmann_json_SOURCE_DIR}/..")
foreach(target IN ITEMS fleetsim_abi_run fleetsim_abi_test fleetsim_cpp_test fleetsim_map_dump)
  target_link_libraries(${target} PRIVATE fleetsim::fleetsim)
  set_target_properties(${target} PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON CXX_EXTENSIONS OFF)
  if(MSVC)
    target_compile_options(${target} PRIVATE /W4 /fp:strict)
  else()
    target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic -fno-fast-math -ffp-contract=off)
  endif()
endforeach()
add_executable(fleetsim_c_test tests/c_smoke.c)
add_executable(fleetsim_struct_sizes tests/struct_sizes.c)
add_executable(fleetsim_map_c_test tests/map_smoke.c)
add_executable(fleetsim_map_world_test tests/map_world.c)
foreach(target IN ITEMS fleetsim_c_test fleetsim_struct_sizes fleetsim_map_c_test fleetsim_map_world_test)
  target_link_libraries(${target} PRIVATE fleetsim::fleetsim)
  set_target_properties(${target} PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF)
  if(MSVC)
    target_compile_options(${target} PRIVATE /W4)
  else()
    target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
  endif()
endforeach()
include(tests/ward-fixture.cmake)
set(test_spec "${CMAKE_CURRENT_SOURCE_DIR}/../sim/generated/robots/a100.json")
set(test_noise "${CMAKE_CURRENT_SOURCE_DIR}/../spec/noise/a100.yaml")
add_test(NAME abi_units COMMAND fleetsim_abi_test "${source_ward}")
add_test(NAME abi_c99 COMMAND fleetsim_c_test "${test_ward}" "${test_spec}" "${test_noise}"
  "${CMAKE_CURRENT_BINARY_DIR}/c-recordings")
add_test(NAME abi_cpp_catalog COMMAND fleetsim_cpp_test catalog
  "${CMAKE_CURRENT_SOURCE_DIR}/../spec/obstacles/catalog.yaml")
add_test(NAME abi_cpp_example COMMAND fleetsim_cpp_test example "${test_ward}" "${test_spec}" "${test_noise}")
add_test(NAME abi_two_worlds COMMAND fleetsim_cpp_test threads "${test_ward}" "${test_spec}" "${test_noise}")
add_test(NAME map_c99 COMMAND fleetsim_map_c_test "${source_ward}" "${ward_id}" ${ward_point_count}
  ${ward_door_count} ${ward_zone_count} ${ward_primitive_count})
add_test(NAME map_world COMMAND fleetsim_map_world_test "${test_ward}" "${source_ward}" "${other_frame_ward}"
  "${test_spec}")
set_tests_properties(abi_c99 abi_cpp_example abi_two_worlds map_world PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 150)
add_test(NAME abi_installed_consumer COMMAND "${CMAKE_COMMAND}"
  "-DBUILD=${CMAKE_CURRENT_BINARY_DIR}" "-DSOURCE=${CMAKE_CURRENT_SOURCE_DIR}/tests/consumer"
  "-DGENERATOR=${CMAKE_GENERATOR}" "-DCC=${CMAKE_C_COMPILER}" "-DCXX=${CMAKE_CXX_COMPILER}"
  "-DMAKE=${CMAKE_MAKE_PROGRAM}" "-DCONFIG=$<CONFIG>"
  -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/consumer/install-test.cmake")
