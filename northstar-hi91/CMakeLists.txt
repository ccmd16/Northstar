cmake_minimum_required(VERSION 3.20)
project(northstar_fw VERSION 0.1.0 LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

set(NS_CORE_SOURCES
    src/core/ns_config.c
    src/core/ns_protocol.c
    src/core/ns_diag.c
    src/core/ns_can_tx.c
    src/core/ns_balance.c
    src/core/ns_hi91.c
)

add_library(northstar_core STATIC ${NS_CORE_SOURCES})
target_include_directories(northstar_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)

if(CMAKE_CROSSCOMPILING AND CMAKE_SYSTEM_PROCESSOR STREQUAL "cortex-m7")
    set(LINKER_SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/firmware/stm32h723vg_sector0.ld")
    set(MAP_FILE "${CMAKE_CURRENT_BINARY_DIR}/northstar_silent_diag.map")

    add_executable(northstar_silent_diag.elf
        firmware/startup_stm32h723.c
        firmware/main_silent_diag.c
    )
    target_include_directories(northstar_silent_diag.elf PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/firmware
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    )
    target_link_libraries(northstar_silent_diag.elf PRIVATE northstar_core gcc)
    target_link_options(northstar_silent_diag.elf PRIVATE
        "-T${LINKER_SCRIPT}"
        "-Wl,-Map=${MAP_FILE}"
        "-Wl,--print-memory-usage"
    )
    set_target_properties(northstar_silent_diag.elf PROPERTIES LINK_DEPENDS "${LINKER_SCRIPT}")

    add_custom_command(TARGET northstar_silent_diag.elf POST_BUILD
        COMMAND "${ARM_OBJCOPY}" -O binary
                "$<TARGET_FILE:northstar_silent_diag.elf>"
                "${CMAKE_CURRENT_BINARY_DIR}/northstar_silent_diag.bin"
        COMMAND "${ARM_SIZE}" "$<TARGET_FILE:northstar_silent_diag.elf>"
        COMMENT "Generating northstar_silent_diag.bin (strictly <= 128 KiB Sector 0)"
    )

    set(BAL_MAP_FILE "${CMAKE_CURRENT_BINARY_DIR}/northstar_balance_fixed_height.map")
    add_executable(northstar_balance_fixed_height.elf
        firmware/startup_stm32h723.c
        firmware/mc02_bmi088_spi2.c
        firmware/mc02_hi91_rx.c
        firmware/main_balance_chassis.c
    )
    target_compile_definitions(northstar_balance_fixed_height.elf PRIVATE NS_HI91_OBSERVER)
    target_include_directories(northstar_balance_fixed_height.elf PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/firmware
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    )
    target_link_libraries(northstar_balance_fixed_height.elf PRIVATE northstar_core m gcc)
    target_link_options(northstar_balance_fixed_height.elf PRIVATE
        "-T${LINKER_SCRIPT}"
        "-Wl,-Map=${BAL_MAP_FILE}"
        "-Wl,--print-memory-usage"
    )
    set_target_properties(northstar_balance_fixed_height.elf PROPERTIES LINK_DEPENDS "${LINKER_SCRIPT}")
    add_custom_command(TARGET northstar_balance_fixed_height.elf POST_BUILD
        COMMAND "${ARM_OBJCOPY}" -O binary
                "$<TARGET_FILE:northstar_balance_fixed_height.elf>"
                "${CMAKE_CURRENT_BINARY_DIR}/northstar_balance_fixed_height.bin"
        COMMAND "${ARM_SIZE}" "$<TARGET_FILE:northstar_balance_fixed_height.elf>"
        COMMENT "Generating northstar_balance_fixed_height.bin (strictly <= 128 KiB Sector 0)"
    )

    set(NS_MC02_CMSIS_ROOT "" CACHE PATH "Directory containing cmsis and cmsis_device_h7")
    if(NS_MC02_CMSIS_ROOT)
        add_executable(northstar_ground_balance.elf
            firmware/startup_stm32h723.c
            firmware/main_ground_balance.c
            firmware/mc02_ground_io.c
            src/core/ns_ground_balance.c
        )
        target_compile_definitions(northstar_ground_balance.elf PRIVATE NS_GROUND_IMAGE)
        target_compile_options(northstar_ground_balance.elf PRIVATE -ffreestanding -fno-math-errno)
        target_include_directories(northstar_ground_balance.elf PRIVATE firmware include)
        target_include_directories(northstar_ground_balance.elf SYSTEM PRIVATE
            "${NS_MC02_CMSIS_ROOT}/cmsis/Include"
            "${NS_MC02_CMSIS_ROOT}/cmsis_device_h7/Include"
        )
        target_link_libraries(northstar_ground_balance.elf PRIVATE northstar_core m gcc)
        configure_file("${LINKER_SCRIPT}" stm32h723vg_sector0.ld COPYONLY)
        target_link_options(northstar_ground_balance.elf PRIVATE "-Tstm32h723vg_sector0.ld"
            "-Wl,-Map=northstar_ground_balance.map")
        set_target_properties(northstar_ground_balance.elf PROPERTIES LINK_DEPENDS
            "${CMAKE_CURRENT_BINARY_DIR}/stm32h723vg_sector0.ld")
        add_custom_command(TARGET northstar_ground_balance.elf POST_BUILD
            COMMAND "${ARM_OBJCOPY}" -O binary "$<TARGET_FILE_NAME:northstar_ground_balance.elf>"
                "northstar_ground_balance.bin"
            COMMAND "${ARM_SIZE}" "$<TARGET_FILE_NAME:northstar_ground_balance.elf>"
        )
    endif()
else()
    enable_testing()
    add_executable(ns_hi91_test tests/test_hi91.c)
    target_link_libraries(ns_hi91_test PRIVATE northstar_core m)
    target_compile_options(ns_hi91_test PRIVATE -Wall -Wextra -Werror)
    add_test(NAME hi91_protocol COMMAND ns_hi91_test)

    add_executable(ns_test_suite tests/test_protocol_and_diag.c)
    target_link_libraries(ns_test_suite PRIVATE northstar_core m)
    target_compile_options(ns_test_suite PRIVATE -Wall -Wextra -Werror)
    add_test(NAME protocol_and_diag_self_test COMMAND ns_test_suite)

    add_executable(ns_ground_balance_test tests/test_ground_balance.c src/core/ns_ground_balance.c)
    target_link_libraries(ns_ground_balance_test PRIVATE northstar_core m)
    target_compile_options(ns_ground_balance_test PRIVATE -Wall -Wextra -Werror)
    add_test(NAME ground_balance_output_test COMMAND ns_ground_balance_test)

    add_executable(ns_payload_test tests/test_payload_pitch.c)
    target_link_libraries(ns_payload_test PRIVATE northstar_core m)
    target_compile_options(ns_payload_test PRIVATE -Wall -Wextra -Werror)
    add_test(NAME loaded_pitch_reference COMMAND ns_payload_test)

    add_executable(ns_replay_cli tools/ns_replay_cli.c)
    target_link_libraries(ns_replay_cli PRIVATE northstar_core m)
    target_compile_options(ns_replay_cli PRIVATE -Wall -Wextra -Werror)
endif()
