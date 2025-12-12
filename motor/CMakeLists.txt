add_library(dc_motor
    driver.c
    encoder.c
    motor.c
    controller.c
)

target_include_directories(dc_motor PUBLIC
    ${CMAKE_CURRENT_LIST_DIR}
)

target_link_libraries(dc_motor
        pico_stdlib
        hardware_pwm
        hardware_irq
        #hardware_gpio
)
