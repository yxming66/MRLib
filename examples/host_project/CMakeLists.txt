cmake_minimum_required(VERSION 3.22)
project(mr_manual_consumer LANGUAGES C CXX)

# Override when this project is copied outside the library repository.
set(MR_LIBRARY_ROOT "${CMAKE_CURRENT_LIST_DIR}/../.." CACHE PATH "MRLib checkout")
if(NOT EXISTS "${MR_LIBRARY_ROOT}/cmake/MrTargets.cmake")
    message(FATAL_ERROR "Set MR_LIBRARY_ROOT to the MRLib checkout; see README.md")
endif()
add_subdirectory("${MR_LIBRARY_ROOT}" mr_library)
add_executable(robot_app app/main.cpp)
target_link_libraries(robot_app PRIVATE
    mr::robotics_arm mr::module_gimbal mr::module_chassis mr::module_attitude
    mr::component_mrlink mr::component_system_analysis mr::component_monitor mr::component_parameter
)

enable_testing()
add_test(NAME robot_app COMMAND robot_app)
