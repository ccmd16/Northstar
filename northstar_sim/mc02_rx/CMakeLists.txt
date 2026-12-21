cmake_minimum_required(VERSION 3.22)
if(NOT CMAKE_TOOLCHAIN_FILE)
  set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_SOURCE_DIR}/cmake/gcc-arm-none-eabi.cmake" CACHE FILEPATH "ARM toolchain")
endif()
project(NorthstarRx C ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(HAL_DIR Drivers/STM32H7xx_HAL_Driver)
set(MCU_FLAGS -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard)
set(LD_SCRIPT ${CMAKE_CURRENT_SOURCE_DIR}/cmake/STM32H723VGTX_FLASH.ld)
set(HAL_SOURCES ${HAL_DIR}/Src/stm32h7xx_hal.c)
foreach(driver cortex fdcan flash flash_ex gpio pwr pwr_ex rcc rcc_ex spi spi_ex adc adc_ex uart uart_ex)
  list(APPEND HAL_SOURCES ${HAL_DIR}/Src/stm32h7xx_hal_${driver}.c)
endforeach()
set(OUT NorthstarRx.elf)
add_executable(${OUT} Core/Src/main.c Core/Src/board.c Core/Src/measure.c Core/Src/sensors.c
  Core/Src/elrs_uart.c rx/ns_elrs.c third_party/crsf-c/crsf.c
  Core/Src/system_stm32h7xx.c Core/Src/no_syscalls.c cmake/startup_stm32h723xx.s
  rx/ns_observe.c rx/ns_sensors.c rx/ns_can.c rx/ns_h7_monitor.c ${HAL_SOURCES})
target_include_directories(${OUT} PRIVATE Core/Inc rx third_party/crsf-c ${HAL_DIR}/Inc ${HAL_DIR}/Inc/Legacy
  Drivers/CMSIS/Include Drivers/CMSIS/Device/ST/STM32H7xx/Include)
target_compile_definitions(${OUT} PRIVATE STM32H723xx USE_HAL_DRIVER HSE_VALUE=24000000U)
target_compile_options(${OUT} PRIVATE ${MCU_FLAGS} -Wall -Wextra -Werror -fno-fast-math
  -ffunction-sections -fdata-sections --specs=nano.specs
  $<$<CONFIG:Debug>:-Og> $<$<CONFIG:Debug>:-g3> $<$<CONFIG:Debug>:-gdwarf-4> $<$<CONFIG:Release>:-Os>)
target_link_options(${OUT} PRIVATE ${MCU_FLAGS} -T${LD_SCRIPT}
  --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections,-Map=NorthstarRx.map -Wl,--print-memory-usage)
set_property(TARGET ${OUT} APPEND PROPERTY LINK_DEPENDS ${LD_SCRIPT})
target_link_libraries(${OUT} PRIVATE m)
find_program(ARM_NM arm-none-eabi-nm HINTS "${TOOLCHAIN_DIR}" REQUIRED)
add_custom_command(TARGET ${OUT} POST_BUILD
  COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${OUT}>
  COMMAND ${CMAKE_COMMAND} -DNM=${ARM_NM} -DELF=$<TARGET_FILE:${OUT}> -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/verify-rx.cmake
  COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${OUT}> NorthstarRx.hex
  COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${OUT}> NorthstarRx.bin VERBATIM)
