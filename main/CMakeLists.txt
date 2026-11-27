idf_component_register(SRCS "main.c" "esp32_serial_transport.c" "param_server.c"
                    INCLUDE_DIRS "."
                    REQUIRES servo esp_timer esp_driver_uart micro_ros_espidf_component car_motion battery imu estimator motor params)
