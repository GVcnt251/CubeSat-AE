idf_component_register(
    SRCS 
        "app_main.c"
        "alignment_buzzer.c"
        "battery.c"
        "camera.c"
        "can_mcp2518fd.c"
        "comms.c"
        "imu.c"
        "manual_wheel.c"
        "wheel.c"
    INCLUDE_DIRS "."
    REQUIRES 
        cube_core
        driver
        esp_driver_spi
        esp_driver_i2c
        esp_driver_gpio
        esp_timer
        esp_adc
        esp_event
        esp_wifi
        esp_netif
        nvs_flash
        lwip
)
if(CUBE_TRACK_PROBE OR CUBE_TRACK_DIRECT)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE CUBE_TRACK_PROBE=1)
endif()
if(CUBE_TRACK_DIRECT)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE CUBE_TRACK_DIRECT=1)
endif()
if(CUBE_TRACK_LIVE)
    set(default_live_axes 4)
    if(CUBE_TRACK_HORIZONTAL_ONLY)
        set(default_live_axes 6)
    endif()
    set(CUBE_TRACK_LIVE_AXES ${default_live_axes} CACHE STRING "Mask of wheel axes for live TRACK")
    if(CUBE_TRACK_HORIZONTAL_ONLY)
        if(CUBE_GIMBAL_TEST OR NOT CUBE_TRACK_LIVE_AXES MATCHES "^(2|4|6)$")
            message(FATAL_ERROR "Optical pulse TRACK requires wheel Y, Z, or both")
        endif()
        set(CUBE_TRACK_HORIZONTAL_SIGN -1 CACHE STRING "Y wheel sign for vertical optical correction")
        set(CUBE_TRACK_Z_SIGN -1 CACHE STRING "Z wheel sign for horizontal optical correction")
        if(NOT CUBE_TRACK_HORIZONTAL_SIGN MATCHES "^(-1|1)$" OR NOT CUBE_TRACK_Z_SIGN MATCHES "^(-1|1)$")
            message(FATAL_ERROR "Optical wheel signs must be 1 or -1")
        endif()
        target_compile_definitions(${COMPONENT_LIB} PRIVATE CUBE_TRACK_HORIZONTAL_ONLY=1
            CUBE_TRACK_HORIZONTAL_SIGN=${CUBE_TRACK_HORIZONTAL_SIGN}
            CUBE_TRACK_Z_SIGN=${CUBE_TRACK_Z_SIGN})
    endif()
    target_sources(${COMPONENT_LIB} PRIVATE track_pointing.c)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE
        CUBE_TRACK_LIVE=1 CUBE_TRACK_LIVE_AXES=${CUBE_TRACK_LIVE_AXES})
endif()
if(CUBE_BENCH_TRACE)
    if(NOT CUBE_TRACK_LIVE)
        message(FATAL_ERROR "Bench traces require live TRACK")
    endif()
    target_sources(${COMPONENT_LIB} PRIVATE bench_trace.c)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE CUBE_BENCH_TRACE=1)
endif()
if(CUBE_WHEEL_MANUAL)
    if(NOT CUBE_TRACK_LIVE)
        message(FATAL_ERROR "Manual wheels require the guarded physical-wheel driver")
    endif()
    target_compile_definitions(${COMPONENT_LIB} PRIVATE CUBE_WHEEL_MANUAL=1)
endif()
if(CUBE_GIMBAL_TEST)
    if(NOT CUBE_TRACK_LIVE OR NOT CUBE_TRACK_LIVE_AXES EQUAL 4)
        message(FATAL_ERROR "The gimbal test needs the limited physical Z axis")
    endif()
    target_compile_definitions(${COMPONENT_LIB} PRIVATE CUBE_GIMBAL_TEST=1)
endif()
if(CUBE_MOTEUS_CONFIG_READ)
    if(CUBE_TRACK_LIVE OR CUBE_TRACK_PROBE OR CUBE_TRACK_DIRECT OR CUBE_GIMBAL_TEST)
        message(FATAL_ERROR "Moteus configuration diagnostics require read-only wheels")
    endif()
    target_compile_definitions(${COMPONENT_LIB} PRIVATE CUBE_MOTEUS_CONFIG_READ=1)
endif()
if(CUBE_TRACK_DARK_TARGET)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE CUBE_TRACK_DARK_TARGET=1)
endif()
