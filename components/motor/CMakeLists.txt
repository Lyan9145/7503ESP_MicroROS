file(GLOB_RECURSE COMPONENT_SRC *.c)

idf_component_register(
	SRCS ${COMPONENT_SRC}
    INCLUDE_DIRS "."
    REQUIRES pwm_motor
    PRIV_REQUIRES esp_timer encoder esp_driver_pcnt battery params
)
