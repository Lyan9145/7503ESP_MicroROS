idf_component_register(SRCS "ekf.c" "heading_ctrl.c" "estimator.c"
                    INCLUDE_DIRS "."
                    REQUIRES esp_timer car_motion motor encoder imu params)
