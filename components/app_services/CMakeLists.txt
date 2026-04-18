idf_component_register(
    SRCS "loadcell_service/loadcell_service.c"
         "loadcell_service/pid.c"
         "loadcell_service/sine_gen.c"
         "loadcell_service/step_logger.c"
         "actuator_service/actuator_service.c"
    INCLUDE_DIRS "loadcell_service"
                 "actuator_service"
    REQUIRES freertos esp_timer cytron_driver piston_dir_driver
)
