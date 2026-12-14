idf_component_register(SRCS "main.c" "behaviors.c" "gnss.c"
    INCLUDE_DIRS "." "../../shared"
    REQUIRES esp-zigbee-lib nvs_flash esp_timer driver sensor_universal zcl_clusters)
