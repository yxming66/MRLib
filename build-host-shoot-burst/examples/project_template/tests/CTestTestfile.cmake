# CMake generated Testfile for 
# Source directory: D:/STM32Projects_HAL/general_infantry/libraries/MRLib/examples/project_template/tests
# Build directory: D:/STM32Projects_HAL/general_infantry/libraries/MRLib/build-host-shoot-burst/examples/project_template/tests
# 
# This file includes the relevant testing commands required for 
# testing this directory and lists subdirectories to be tested as well.
add_test([=[cmd_center_manual]=] "D:/STM32Projects_HAL/general_infantry/libraries/MRLib/build-host-shoot-burst/examples/project_template/tests/cmd_center_example_tests.exe")
set_tests_properties([=[cmd_center_manual]=] PROPERTIES  _BACKTRACE_TRIPLES "D:/STM32Projects_HAL/general_infantry/libraries/MRLib/examples/project_template/tests/CMakeLists.txt;18;add_test;D:/STM32Projects_HAL/general_infantry/libraries/MRLib/examples/project_template/tests/CMakeLists.txt;0;")
add_test([=[cmd_center_multi_source]=] "D:/STM32Projects_HAL/general_infantry/libraries/MRLib/build-host-shoot-burst/examples/project_template/tests/cmd_center_example_tests.exe" "multi")
set_tests_properties([=[cmd_center_multi_source]=] PROPERTIES  _BACKTRACE_TRIPLES "D:/STM32Projects_HAL/general_infantry/libraries/MRLib/examples/project_template/tests/CMakeLists.txt;19;add_test;D:/STM32Projects_HAL/general_infantry/libraries/MRLib/examples/project_template/tests/CMakeLists.txt;0;")
add_test([=[cmd_center_missing_selector]=] "D:/STM32Projects_HAL/general_infantry/libraries/MRLib/build-host-shoot-burst/examples/project_template/tests/cmd_center_example_tests.exe" "no-selector")
set_tests_properties([=[cmd_center_missing_selector]=] PROPERTIES  _BACKTRACE_TRIPLES "D:/STM32Projects_HAL/general_infantry/libraries/MRLib/examples/project_template/tests/CMakeLists.txt;20;add_test;D:/STM32Projects_HAL/general_infantry/libraries/MRLib/examples/project_template/tests/CMakeLists.txt;0;")
add_test([=[cmd_center_custom_selector]=] "D:/STM32Projects_HAL/general_infantry/libraries/MRLib/build-host-shoot-burst/examples/project_template/tests/cmd_center_example_tests.exe" "custom-selector")
set_tests_properties([=[cmd_center_custom_selector]=] PROPERTIES  _BACKTRACE_TRIPLES "D:/STM32Projects_HAL/general_infantry/libraries/MRLib/examples/project_template/tests/CMakeLists.txt;21;add_test;D:/STM32Projects_HAL/general_infantry/libraries/MRLib/examples/project_template/tests/CMakeLists.txt;0;")
