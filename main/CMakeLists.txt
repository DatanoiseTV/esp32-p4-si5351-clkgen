idf_component_register(
    SRCS "main.c" "web_server.c" "eth_init.c" "freq_counter.c" "calibrate.c" "drift_comp.c"
    INCLUDE_DIRS "."
    REQUIRES si5351 esp_http_server esp_netif esp_eth nvs_flash json
             esp_driver_pcnt esp_driver_gptimer
    EMBED_FILES "index.html"
)
