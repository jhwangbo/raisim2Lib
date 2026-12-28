cmake_minimum_required(VERSION 3.20)
project(rayrai_motor_workbench LANGUAGES CXX)
get_filename_component(default_sdk "${CMAKE_CURRENT_SOURCE_DIR}/../../.." ABSOLUTE)
set(RAISIM_SDK "${default_sdk}" CACHE PATH "RaiSim SDK checkout")
list(PREPEND CMAKE_PREFIX_PATH "${RAISIM_SDK}/raisim" "${RAISIM_SDK}/rayrai")
find_package(Python 3.10 COMPONENTS Interpreter Development.Module REQUIRED)
find_package(rayrai CONFIG REQUIRED)
add_subdirectory("${RAISIM_SDK}/thirdParty/nanobind" nanobind)
nanobind_add_module(rayrai_motor_workbench Workbench.cpp)
target_compile_features(rayrai_motor_workbench PRIVATE cxx_std_20)
target_link_libraries(rayrai_motor_workbench PRIVATE rayrai)
target_compile_definitions(rayrai_motor_workbench PRIVATE NOMINMAX SDL_MAIN_HANDLED)
if(MSVC)
    target_compile_options(rayrai_motor_workbench PRIVATE /utf-8)
endif()
set_target_properties(rayrai_motor_workbench PROPERTIES
    LIBRARY_OUTPUT_DIRECTORY_RELEASE "${CMAKE_CURRENT_BINARY_DIR}"
    RUNTIME_OUTPUT_DIRECTORY_RELEASE "${CMAKE_CURRENT_BINARY_DIR}")
include(CTest)
if(BUILD_TESTING)
    add_test(NAME rayrai_motor_workbench.native
        COMMAND "${Python_EXECUTABLE}" -B -m unittest discover -s examples/motor_workbench/tests -p test_motor_native.py)
    set_tests_properties(rayrai_motor_workbench.native PROPERTIES
        WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../../.."
        ENVIRONMENT "RAISIM_MOTOR_BUILD=${CMAKE_CURRENT_BINARY_DIR};RAISIM_SDK=${RAISIM_SDK}"
        RUN_SERIAL TRUE LABELS "rayrai;motor")
endif()
