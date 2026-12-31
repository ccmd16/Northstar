cmake_minimum_required(VERSION 3.20)
project(northstar_link LANGUAGES C)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

get_filename_component(ROOT "../.." ABSOLUTE)
set(LINK_SRC "${ROOT}/src/link")
include_directories("${ROOT}/include" "${ROOT}/firmware" "${CMAKE_CURRENT_SOURCE_DIR}")
add_compile_options(-Wall -Wextra -Werror)

if(CMAKE_CROSSCOMPILING AND CMAKE_SYSTEM_PROCESSOR STREQUAL "cortex-m7")
    add_library(mc02_lower_link STATIC mc02_lower_link.c mc02_rs485.c "${LINK_SRC}/ns_link.c")
    add_executable(mc02_upper_diag.elf
        startup_upper.c main_upper_diag.c mc02_rs485.c
        "${LINK_SRC}/ns_link.c" "${LINK_SRC}/ns_upper_diag.c")
    target_compile_options(mc02_upper_diag.elf PRIVATE -ffreestanding)
    target_link_libraries(mc02_upper_diag.elf PRIVATE c gcc)
    configure_file("../stm32h723vg_sector0.ld" upper.ld COPYONLY)
    target_link_options(mc02_upper_diag.elf PRIVATE "-Tupper.ld" "-Wl,-Map=mc02_upper_diag.map")
    set_target_properties(mc02_upper_diag.elf PROPERTIES LINK_DEPENDS "${CMAKE_CURRENT_BINARY_DIR}/upper.ld")
    add_custom_command(TARGET mc02_upper_diag.elf POST_BUILD
        COMMAND "${ARM_OBJCOPY}" -O binary mc02_upper_diag.elf mc02_upper_diag.bin
        COMMAND "${ARM_SIZE}" mc02_upper_diag.elf)
else()
    enable_testing()
    add_executable(test_link "${ROOT}/tests/test_link.c" mc02_lower_link.c
        "${LINK_SRC}/ns_link.c" "${LINK_SRC}/ns_upper_diag.c")
    foreach(test framing wheels identity commit faults)
        add_test(NAME link_${test} COMMAND test_link ${test})
    endforeach()
endif()
