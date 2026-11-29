idf_component_register(SRCS "main.c" "setup.c" "usb_audio.c" "atvv_adpcm.c" "sbc/sbc.c" "sbc/sbc_primitives.c" INCLUDE_DIRS "." REQUIRES esp_driver_gpio espressif__esp_tinyusb bt nvs_flash esp_wifi esp_event esp_netif esp_http_server json)

idf_component_get_property(tinyusb_target espressif__tinyusb COMPONENT_LIB)
target_compile_definitions(${tinyusb_target} PUBLIC
    CFG_TUD_AUDIO=1
    CFG_TUD_AUDIO_ENABLE_EP_IN=1
    CFG_TUD_AUDIO_FUNC_1_EP_IN_SZ_MAX=32
    CFG_TUD_AUDIO_FUNC_1_EP_IN_SW_BUF_SZ=512)
idf_build_set_property(LINK_OPTIONS "-Wl,--wrap=tud_descriptor_string_cb" APPEND)
