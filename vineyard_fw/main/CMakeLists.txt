idf_component_register(SRCS "vineyard_fw.c" "motor.c" "wifi_ctrl.c" "i2c_scan.c" "mpu6050.c"
                    INCLUDE_DIRS "."
                    EMBED_FILES "index.html" "imu.html")
