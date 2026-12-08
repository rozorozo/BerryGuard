idf_component_register(
    SRCS "app_driver.c" "app_main.c"
    INCLUDE_DIRS "."
    REQUIRES
        driver
        esp_timer
        nvs_flash
        esp_rainmaker
        rmaker_app_network
        rmaker_app_insights
)