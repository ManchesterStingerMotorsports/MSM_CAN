if(ESP_PLATFORM)
    idf_component_register(
        REQUIRED_IDF_TARGETS esp32s3 esp32p4
        SRCS "ports/esp32/platform.cpp" "ports/esp32/socket.cpp"
        INCLUDE_DIRS "."
        PRIV_REQUIRES esp_driver_twai esp_driver_gpio esp_timer
    )
    target_compile_features(${COMPONENT_LIB} PUBLIC cxx_std_17)
endif()
