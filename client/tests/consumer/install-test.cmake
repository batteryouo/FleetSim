execute_process(COMMAND "${CMAKE_COMMAND}" --install "${BUILD}" --prefix "${BUILD}/consumer-prefix"
  --config "${CONFIG}" COMMAND_ERROR_IS_FATAL ANY)
execute_process(COMMAND "${CMAKE_COMMAND}" -S "${SOURCE}" -B "${BUILD}/consumer-build" -G "${GENERATOR}"
  "-DCMAKE_PREFIX_PATH=${BUILD}/consumer-prefix" "-DCMAKE_C_COMPILER=${CC}" "-DCMAKE_CXX_COMPILER=${CXX}"
  "-DCMAKE_MAKE_PROGRAM=${MAKE}" "-DCMAKE_BUILD_TYPE=${CONFIG}" COMMAND_ERROR_IS_FATAL ANY)
execute_process(COMMAND "${CMAKE_COMMAND}" --build "${BUILD}/consumer-build" --config "${CONFIG}"
  COMMAND_ERROR_IS_FATAL ANY)
execute_process(COMMAND "${CMAKE_CTEST_COMMAND}" --test-dir "${BUILD}/consumer-build" --build-config "${CONFIG}"
  --output-on-failure COMMAND_ERROR_IS_FATAL ANY)
