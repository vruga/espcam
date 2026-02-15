idf_component_register(
    SRCS
        "main.c"
        "fountain.c"
        "transport.c"
        "camera.c"
        "demo_image.c"
    INCLUDE_DIRS "."
    REQUIRES espressif__esp32-camera esp_wifi esp_netif nvs_flash esp_event
)
