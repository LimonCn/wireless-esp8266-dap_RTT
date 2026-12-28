set(COMPONENT_ADD_INCLUDEDIRS "${PROJECT_PATH}")
set(COMPONENT_SRCS
    main.c timer.c tcp_server.c usbip_server.c DAP_handle.c
    uart_bridge.c wifi_handle.c
    rtt_telnet.c wifi_config_portal.c)

set(COMPONENT_PRIV_REQUIRES
    app_update esp_http_server esp_driver_usb_serial_jtag nvs_flash esp_wifi
    esp_ringbuf DAP USBIP elaphureLink)
    
if(CONFIG_USE_WEBSOCKET_DAP)
    list(APPEND COMPONENT_SRCS "websocket_server.c")
endif()

register_component()

