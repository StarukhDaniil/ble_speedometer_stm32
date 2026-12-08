add_library(speedometer STATIC
    speedometer.c
)

target_include_directories(speedometer PUBLIC Inc)

target_link_libraries(speedometer PRIVATE
    stm32cubemx
    ble_app
    m
)