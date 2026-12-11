idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES
        dap_player
        dap_library
        dap_playback
        dap_server
)
