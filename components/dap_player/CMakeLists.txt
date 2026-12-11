idf_component_register(
    SRCS
       "dap_player.c"
    INCLUDE_DIRS
        "include"
    PRIV_INCLUDE_DIRS
        "."
    REQUIRES
        esp_codec_dev gmf_core gmf_loader esp_board_manager
)
