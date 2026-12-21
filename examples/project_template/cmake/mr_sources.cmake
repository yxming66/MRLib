# 新板：在创建固件目标和 stm32cubemx 后 include 本文件。
set(MR_LIBRARY_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../libraries/MRLib"
    CACHE PATH "Path to MRLib")
if(NOT EXISTS "${MR_LIBRARY_ROOT}/CMakeLists.txt")
    message(FATAL_ERROR "MRLib missing: run git submodule update --init --recursive")
endif()
set(MRLIB_BUILD_HOST_TESTS OFF CACHE BOOL "Build MRLib host tests" FORCE)
add_subdirectory("${MR_LIBRARY_ROOT}" mr_library)

# 只打开本板实际使用的功能。每个开关同步选择 app 源码、MRLib target、
# BSP 驱动、端点登记和 Task_Init 创建入口。
option(MR_EXAMPLE_ENABLE_CHASSIS "Add chassis task and CmdCenter example" OFF)
option(MR_EXAMPLE_ENABLE_DR16 "Receive DR16 on a configured UART" OFF)
option(MR_EXAMPLE_ENABLE_UART_ENDPOINTS "Register UART endpoints for project protocols" OFF)
option(MR_EXAMPLE_ENABLE_IMU "Read BMI088 on configured SPI/GPIO endpoints" OFF)
option(MR_EXAMPLE_ENABLE_SPI_ENDPOINTS "Register SPI endpoints for project devices" OFF)
option(MR_EXAMPLE_ENABLE_GPIO_ENDPOINTS "Register GPIO endpoints for project devices" OFF)
option(MR_EXAMPLE_ENABLE_GIMBAL "Add the two-axis DM gimbal task example" OFF)
option(MR_EXAMPLE_ENABLE_SHOOT "Add the RM shooter task example" OFF)
option(MR_EXAMPLE_ENABLE_PWM_ENDPOINTS "Register the optional H723 PWM endpoint table" OFF)

set(APP_SOURCES app/app_init.cpp)
set(BOARD_SOURCES
    "${MR_LIBRARY_ROOT}/User/bsp/mm.c"
    "${MR_LIBRARY_ROOT}/User/bsp/time.c"
    board/time_source.c
    board/endpoints.c)
set(EXTRA_DEVICE_SOURCES)
set(MR_TARGETS)

set(_MR_EXAMPLE_NEEDS_FDCAN OFF)
if(MR_EXAMPLE_ENABLE_CHASSIS)
    set(_MR_EXAMPLE_NEEDS_FDCAN ON)
    list(APPEND APP_SOURCES app/cmd_center.cpp app/chassis_task.cpp)
    list(APPEND MR_TARGETS mr::module_chassis)
endif()
if(MR_EXAMPLE_ENABLE_GIMBAL)
    set(_MR_EXAMPLE_NEEDS_FDCAN ON)
    list(APPEND APP_SOURCES app/gimbal_task.cpp app/gimbal_assembly.cpp)
    list(APPEND MR_TARGETS mr::module_gimbal)
endif()
if(MR_EXAMPLE_ENABLE_SHOOT)
    set(_MR_EXAMPLE_NEEDS_FDCAN ON)
    list(APPEND APP_SOURCES app/shoot.cpp)
    list(APPEND MR_TARGETS mr::module_shoot)
endif()
if(_MR_EXAMPLE_NEEDS_FDCAN)
    list(APPEND BOARD_SOURCES
        "${MR_LIBRARY_ROOT}/User/bsp/fdcan.c"
        board/fdcan_endpoints.c)
endif()

if(MR_EXAMPLE_ENABLE_DR16 OR MR_EXAMPLE_ENABLE_IMU OR
   MR_EXAMPLE_ENABLE_UART_ENDPOINTS OR MR_EXAMPLE_ENABLE_SPI_ENDPOINTS)
    list(APPEND BOARD_SOURCES
        "${MR_LIBRARY_ROOT}/User/bsp/dma.c"
        board/dma_policy.c)
endif()
if(MR_EXAMPLE_ENABLE_DR16)
    list(APPEND APP_SOURCES app/remote_control_task.cpp)
    list(APPEND EXTRA_DEVICE_SOURCES "${MR_LIBRARY_ROOT}/User/device/dr16.c")
endif()
if(MR_EXAMPLE_ENABLE_IMU)
    list(APPEND APP_SOURCES app/imu_task.cpp)
    list(APPEND EXTRA_DEVICE_SOURCES "${MR_LIBRARY_ROOT}/User/device/bmi088.c")
    list(APPEND MR_TARGETS mr::module_attitude)
endif()
if(MR_EXAMPLE_ENABLE_DR16 OR MR_EXAMPLE_ENABLE_UART_ENDPOINTS)
    list(APPEND BOARD_SOURCES
        "${MR_LIBRARY_ROOT}/User/bsp/uart.c"
        board/uart_endpoints.c)
endif()
if(MR_EXAMPLE_ENABLE_IMU OR MR_EXAMPLE_ENABLE_SPI_ENDPOINTS)
    list(APPEND BOARD_SOURCES
        "${MR_LIBRARY_ROOT}/User/bsp/spi.c"
        board/spi_endpoints.c)
endif()
if(MR_EXAMPLE_ENABLE_IMU OR MR_EXAMPLE_ENABLE_GPIO_ENDPOINTS)
    list(APPEND BOARD_SOURCES
        "${MR_LIBRARY_ROOT}/User/bsp/gpio.c"
        board/gpio_endpoints.c)
endif()
if(MR_EXAMPLE_ENABLE_PWM_ENDPOINTS)
    list(APPEND BOARD_SOURCES
        "${MR_LIBRARY_ROOT}/User/bsp/pwm.c"
        board/pwm_endpoints.c)
endif()

# Keep the C app and C board adapter on the same feature selection.
set(MR_EXAMPLE_FEATURE_DEFINITIONS
    APP_EXAMPLE_ENABLE_CHASSIS=$<BOOL:${MR_EXAMPLE_ENABLE_CHASSIS}>
    APP_EXAMPLE_ENABLE_DR16=$<BOOL:${MR_EXAMPLE_ENABLE_DR16}>
    APP_EXAMPLE_ENABLE_UART_ENDPOINTS=$<BOOL:${MR_EXAMPLE_ENABLE_UART_ENDPOINTS}>
    APP_EXAMPLE_ENABLE_IMU=$<BOOL:${MR_EXAMPLE_ENABLE_IMU}>
    APP_EXAMPLE_ENABLE_SPI_ENDPOINTS=$<BOOL:${MR_EXAMPLE_ENABLE_SPI_ENDPOINTS}>
    APP_EXAMPLE_ENABLE_GPIO_ENDPOINTS=$<BOOL:${MR_EXAMPLE_ENABLE_GPIO_ENDPOINTS}>
    APP_EXAMPLE_ENABLE_GIMBAL=$<BOOL:${MR_EXAMPLE_ENABLE_GIMBAL}>
    APP_EXAMPLE_ENABLE_SHOOT=$<BOOL:${MR_EXAMPLE_ENABLE_SHOOT}>
    APP_EXAMPLE_ENABLE_PWM_ENDPOINTS=$<BOOL:${MR_EXAMPLE_ENABLE_PWM_ENDPOINTS}>
    $<$<BOOL:${MR_EXAMPLE_ENABLE_CHASSIS}>:MRLIB_APP_CHASSIS_TASK=1>
    $<$<BOOL:${MR_EXAMPLE_ENABLE_DR16}>:MRLIB_APP_REMOTE_TASK=1>
    $<$<BOOL:${MR_EXAMPLE_ENABLE_IMU}>:MRLIB_APP_IMU_TASK=1>
    $<$<BOOL:${MR_EXAMPLE_ENABLE_GIMBAL}>:MRLIB_APP_GIMBAL_TASK=1>
    $<$<BOOL:${MR_EXAMPLE_ENABLE_SHOOT}>:MRLIB_APP_SHOOT_TASK=1>)

add_library(board_adapter OBJECT ${BOARD_SOURCES})
target_include_directories(board_adapter PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}"
    "${MR_LIBRARY_ROOT}/User")
target_compile_definitions(board_adapter PUBLIC ${MR_EXAMPLE_FEATURE_DEFINITIONS})
target_link_libraries(board_adapter PUBLIC stm32cubemx)
target_compile_options(board_adapter PRIVATE -Wall -Wextra -Wpedantic)

target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${APP_SOURCES} ${EXTRA_DEVICE_SOURCES})
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}"
    "${MR_LIBRARY_ROOT}/User")
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE ${MR_EXAMPLE_FEATURE_DEFINITIONS})

# CubeMX normally links with the plain signature; preserve it here.
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
    board_adapter
    ${MR_TARGETS})

if(APP_SOURCES)
    set_source_files_properties(${APP_SOURCES} PROPERTIES
        COMPILE_OPTIONS "-Wall;-Wextra;-Wpedantic")
endif()
