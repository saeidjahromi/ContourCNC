cmake_minimum_required(VERSION 3.25)
project(ContourPlannerReview LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
get_filename_component(CONTOUR_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
find_package(Qt6 6.8 REQUIRED COMPONENTS Core Network)
set(CMAKE_AUTOMOC ON)
add_compile_definitions(NOMINMAX WIN32_LEAN_AND_MEAN)
# Operating-system layer. This review project is Windows-only (it was last built before the
# platform layer existed and has not been rebuilt since).
file(GLOB CONTOUR_PLATFORM_SOURCES "${CONTOUR_ROOT}/src/platform/windows/*.cpp")
add_library(planner_review STATIC
  ${CONTOUR_PLATFORM_SOURCES}
  "${CONTOUR_ROOT}/src/domain/types.cpp"
  "${CONTOUR_ROOT}/src/programs/validation.cpp"
  "${CONTOUR_ROOT}/src/programs/restart.cpp"
  "${CONTOUR_ROOT}/src/planner/plan.cpp"
  "${CONTOUR_ROOT}/src/planner/engine_client.cpp")
target_include_directories(planner_review PUBLIC "${CONTOUR_ROOT}/include" "${CONTOUR_ROOT}/third_party/nlohmann/include")
target_link_libraries(planner_review PUBLIC Qt6::Core)
if(MSVC)
  target_compile_options(planner_review PRIVATE /W4 /permissive- /utf-8 /EHsc /fp:precise)
endif()
add_executable(planner_tests "${CONTOUR_ROOT}/tests/planner_tests.cpp")
target_link_libraries(planner_tests PRIVATE planner_review)
add_executable(planner_protocol_fixture "${CONTOUR_ROOT}/tests/planner_protocol_fixture.cpp")
add_executable(planner_long_run "${CONTOUR_ROOT}/tests/planner_long_run.cpp")
target_link_libraries(planner_long_run PRIVATE planner_review)
add_executable(probing_tests "${CONTOUR_ROOT}/tests/probing_tests.cpp" "${CONTOUR_ROOT}/src/service/probing.cpp")
target_link_libraries(probing_tests PRIVATE planner_review)
add_library(service_review STATIC
  "${CONTOUR_ROOT}/src/domain/state.cpp"
  "${CONTOUR_ROOT}/src/persistence/store.cpp"
  "${CONTOUR_ROOT}/src/persistence/ownership.cpp"
  "${CONTOUR_ROOT}/src/controllers/pokeys.cpp"
  "${CONTOUR_ROOT}/src/controllers/simulator.cpp"
  "${CONTOUR_ROOT}/src/ipc/protocol.cpp"
  "${CONTOUR_ROOT}/src/ipc/client.cpp"
  "${CONTOUR_ROOT}/include/contour/ipc/client.hpp"
  "${CONTOUR_ROOT}/src/service/core.cpp"
  "${CONTOUR_ROOT}/src/service/probing.cpp")
target_include_directories(service_review PRIVATE "${CONTOUR_ROOT}/native")
target_link_libraries(service_review PUBLIC planner_review Qt6::Network)
add_executable(ContourMotionService "${CONTOUR_ROOT}/apps/service_main.cpp")
target_link_libraries(ContourMotionService PRIVATE service_review)
add_executable(service_tests "${CONTOUR_ROOT}/tests/service_tests.cpp")
target_link_libraries(service_tests PRIVATE service_review)
add_executable(service_review_tests "${CONTOUR_ROOT}/tests/service_review_tests.cpp")
target_link_libraries(service_review_tests PRIVATE service_review)
add_executable(planner_service_retention "${CONTOUR_ROOT}/tests/planner_service_retention.cpp")
target_link_libraries(planner_service_retention PRIVATE service_review)
add_executable(planner_startup_stress "${CONTOUR_ROOT}/tests/planner_startup_stress.cpp")
target_link_libraries(planner_startup_stress PRIVATE service_review)
add_executable(native_adapter_tests "${CONTOUR_ROOT}/tests/native_adapter_tests.cpp")
target_link_libraries(native_adapter_tests PRIVATE service_review)
add_executable(planner_jog_transition_review "${CONTOUR_ROOT}/tests/planner_jog_transition_review.cpp")
target_link_libraries(planner_jog_transition_review PRIVATE service_review)
add_executable(planner_ipc_session_review "${CONTOUR_ROOT}/tests/planner_ipc_session_review.cpp")
target_link_libraries(planner_ipc_session_review PRIVATE service_review)
add_executable(planner_reconnect_review "${CONTOUR_ROOT}/tests/planner_reconnect_review.cpp")
target_link_libraries(planner_reconnect_review PRIVATE service_review)
