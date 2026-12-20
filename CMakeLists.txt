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
set(CMAKE_PROJECT_NAME XeCanBang)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C CXX ASM)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}) 

# Đảm bảo bật thư viện toán học tốc độ cao phần cứng (Fast Math)
target_link_libraries(${CMAKE_PROJECT_NAME} m)

# Ép tối ưu hóa O3 (Tốc độ cao nhất) cho riêng project này
target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE -O3)

# Bật hỗ trợ in số float cho hàm printf (tương đương tick box trong STM32CubeIDE)
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE -u _printf_float)

# (Tùy chọn) Bật hỗ trợ đọc số float cho hàm scanf nếu bạn có dùng
# target_link_options(${CMAKE_PROJECT_NAME} PRIVATE -u _scanf_float)

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    Core/Src/icm20948_src/icm20948.c
    Core/Src/lora_src/lora.c
    Core/Src/pid_src/pid.c
    Core/Src/encoder_src/encoder.c
    Core/Src/xvuz_src/xvuz.c
    Core/Src/lpf_src/lpf.c
    Core/Src/vqf_src/vqf.cpp
    Core/Src/vqf_src/vqf_wrapper.cpp
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    Core/Inc/icm20948_inc
    Core/Inc/lora_inc
    Core/Inc/pid_inc
    Core/Inc/encoder_inc
    Core/Inc/xvuz_inc
    Core/Inc/lpf_inc
    Core/Inc/vqf_inc
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
    VQF_SINGLE_PRECISION
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

# Tìm công cụ objcopy
find_program(OBJCOPY arm-none-eabi-objcopy)

# Lệnh tự động tạo file .hex và .bin sau khi build xong file .elf
add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND ${OBJCOPY} -O ihex $<TARGET_FILE:${CMAKE_PROJECT_NAME}> ${CMAKE_PROJECT_NAME}.hex
    COMMAND ${OBJCOPY} -O binary $<TARGET_FILE:${CMAKE_PROJECT_NAME}> ${CMAKE_PROJECT_NAME}.bin
    COMMENT "Đang tạo file .hex và .bin cho STM32..."
)
