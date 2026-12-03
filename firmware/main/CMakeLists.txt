idf_component_register(
    SRCS 
        "app_main.c"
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
    set(CUBE_TRACK_LIVE_AXES 4 CACHE STRING "Mask of wheel axes for live TRACK")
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
