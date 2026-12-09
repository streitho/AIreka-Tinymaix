set(TARGET_REQUIRED_LIBS freertos ble mbedtls usb_stack shell usb_stdio)
add_definitions(-DAI_ENABLE_BLE=1)

set(BSP_COMMON_DIR ${CMAKE_SOURCE_DIR}/bsp/bsp_common)
set(PROJ_ROOT_DIR  ${CMAKE_CURRENT_LIST_DIR}/../..)

set(TARGET_REQUIRED_PRIVATE_INCLUDE
    ${CMAKE_CURRENT_LIST_DIR}
    ${PROJ_ROOT_DIR}/apps/common
    ${PROJ_ROOT_DIR}/components/tinymaix/include
    ${PROJ_ROOT_DIR}/components/tinymaix/src
    ${PROJ_ROOT_DIR}/models
    ${BSP_COMMON_DIR}/mcu_lcd
    ${CMAKE_SOURCE_DIR}/examples/ble
)

set(TARGET_REQUIRED_SRCS
    ${PROJ_ROOT_DIR}/apps/common/FreeRTOS_port.c
    ${PROJ_ROOT_DIR}/apps/common/m0s_audio_mel.c
    ${PROJ_ROOT_DIR}/apps/common/m0s_imu.c
    ${PROJ_ROOT_DIR}/apps/common/m0s_display.c
    ${PROJ_ROOT_DIR}/apps/common/m0s_ai_engine.c
    ${PROJ_ROOT_DIR}/apps/common/m0s_ble.c
    ${PROJ_ROOT_DIR}/apps/common/m0s_app_main.c
    ${PROJ_ROOT_DIR}/components/tinymaix/src/tm_model.c
    ${PROJ_ROOT_DIR}/components/tinymaix/src/tm_layers.c
    ${PROJ_ROOT_DIR}/components/tinymaix/src/tm_layers_O1.c
    ${PROJ_ROOT_DIR}/components/tinymaix/src/tm_layers_fp8.c
    ${PROJ_ROOT_DIR}/components/tinymaix/src/tm_stat.c
    ${PROJ_ROOT_DIR}/components/tinymaix/src/fomo.c
    ${BSP_COMMON_DIR}/mcu_lcd/mcu_lcd.c
    ${BSP_COMMON_DIR}/mcu_lcd/st7735s.c
    ${BSP_COMMON_DIR}/mcu_lcd/font.c
    ${CMAKE_SOURCE_DIR}/examples/ble/bl_irq.c
)

set(LINKER_SCRIPT ${CMAKE_SOURCE_DIR}/examples/ble/bl702_flash_ble.ld)
set(mains main.c)
generate_bin()
