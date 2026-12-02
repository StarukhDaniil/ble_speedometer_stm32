add_library(ble_app STATIC
    ble_app.c
)

target_include_directories(ble_app PUBLIC Inc)

target_link_libraries(ble_app PRIVATE
    stm32cubemx
    speedometer
)