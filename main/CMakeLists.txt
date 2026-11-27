idf_component_register(SRCS "main.c" "setup.c" INCLUDE_DIRS "." REQUIRES esp_driver_gpio espressif__esp_tinyusb bt nvs_flash esp_wifi esp_event esp_netif esp_http_server json)
