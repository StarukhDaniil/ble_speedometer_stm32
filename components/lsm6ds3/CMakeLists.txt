add_library(lsm6ds3 STATIC lsm6ds3.c lsm6ds3_transport.c)
target_include_directories(lsm6ds3 PUBLIC Inc)
target_link_libraries(lsm6ds3 PUBLIC stm32cubemx)
