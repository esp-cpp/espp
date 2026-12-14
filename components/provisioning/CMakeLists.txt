idf_component_register(
    INCLUDE_DIRS "include"
    SRC_DIRS "src"
    REQUIRES esp_http_server nvs wifi base_component pthread
)
