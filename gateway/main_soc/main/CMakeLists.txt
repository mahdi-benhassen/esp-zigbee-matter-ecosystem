idf_component_register(SRCS "gateway_main.c" "matter_bridge.cpp"
    INCLUDE_DIRS "." "../../../shared"
    REQUIRES network_fsm esp_matter esp_timer nvs_flash driver)
target_compile_options(${COMPONENT_LIB} PRIVATE $<$<COMPILE_LANGUAGE:CXX>:-Wno-deprecated-declarations>)
