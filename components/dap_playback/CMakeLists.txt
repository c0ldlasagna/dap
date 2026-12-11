idf_component_register(
    SRCS "dap_playback.c"
    INCLUDE_DIRS "include"
    REQUIRES
        dap_library
        dap_player
        esp_common
        esp_hw_support
        freertos
    PRIV_REQUIRES
        heap
        log
)
