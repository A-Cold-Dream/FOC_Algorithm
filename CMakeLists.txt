cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME FOC_Algorithm)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    Middlewares/FOC/Generated/My_FOC.c
    BSP/KEY/key.c
    BSP/LED/led.c
    BSP/CAN/can.c
    BSP/MT6701/MT6701CT.c
    BSP/UART/uart.c
    APP/Services/motor_control.c
    APP/Tasks/uart_app.c
    APP/Tasks/adc_app.c
    APP/Tasks/can_app.c
    System/system_init.c
)

# Debug下仅优化20 kHz采样和控制中断路径，给串口、CAN和按键任务留出执行时间
set_source_files_properties(
    Middlewares/FOC/Generated/My_FOC.c
    APP/Services/motor_control.c
    APP/Tasks/adc_app.c
    BSP/MT6701/MT6701CT.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_adc.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_dma.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_spi.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_tim.c
    TARGET_DIRECTORY ${CMAKE_PROJECT_NAME} STM32_Drivers
    PROPERTIES COMPILE_OPTIONS "$<$<CONFIG:Debug>:-O2>"
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    Middlewares/FOC/Generated
    BSP/KEY
    BSP/LED
    BSP/CAN
    BSP/MT6701
    BSP/UART
    APP/Services
    APP/Tasks
    System
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
