idf_component_register(SRCS "network_fsm.c" "registry.c" "project.c"
    INCLUDE_DIRS "include" "../../../../shared"
    REQUIRES esp_event nvs_flash esp_timer esp-zigbee-lib driver)
