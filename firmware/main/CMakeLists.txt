idf_component_register(
    SRCS
        "main.cpp"
        "mpu6050.cpp"
        "bts7960_motor.cpp"
        "quad_encoder.cpp"
        "balance_controller.cpp"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_gpio esp_driver_i2c esp_driver_ledc esp_driver_pcnt esp_timer freertos log
)

target_compile_features(${COMPONENT_LIB} PUBLIC cxx_std_20)
