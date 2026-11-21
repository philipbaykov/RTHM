idf_component_register(
    SRCS
        "main.c"
        "config.c"
        "acquisition.c"
        "classifier.c"
        "ble.c"
        "memory.c"
        "motion.c"
        "seg_ble.c"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_gpio esp_driver_spi esp_driver_i2c esp_timer bt
)

# Optional per-build override of SEGMENT_OUTPUT_BLE (config.h):
#   idf.py -DSEGMENT_OUTPUT_BLE=1 build   -> ECG segments to the phone over BLE
#   idf.py -DSEGMENT_OUTPUT_BLE=0 build   -> ECG segments to ecg_viewer.py over serial
if(DEFINED SEGMENT_OUTPUT_BLE)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE SEGMENT_OUTPUT_BLE=${SEGMENT_OUTPUT_BLE})
    message(STATUS "SEGMENT_OUTPUT_BLE=${SEGMENT_OUTPUT_BLE}")
endif()
