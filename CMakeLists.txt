if(CONFIG_ZMK_ZEROSHIFT)
  target_sources(app PRIVATE src/zeroshift/modules.c src/zeroshift/modules_relay.c)
  if(CONFIG_ZMK_STUDIO_RPC)
    set(descriptor "${CMAKE_CURRENT_SOURCE_DIR}/config/zeroshift.json")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${descriptor}")
    file(READ "${descriptor}" description)
    if(SNIPPET MATCHES "polaris-rc-right")
      # Right-central build: Studio runs on the right, the display stays on the left.
      string(JSON description SET "${description}" central "\"right\"")
      target_compile_definitions(app PRIVATE POLARIS_LEFT_DISPLAY_SLOT=1)
    elseif(SNIPPET MATCHES "polaris-display")
      target_compile_definitions(app PRIVATE POLARIS_LEFT_DISPLAY_SLOT=1)
    else()
      # Builds without the display driver only expose the input socket.
      string(JSON description REMOVE "${description}" left 1)
    endif()
    file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/descriptor.json" "${description}")
    generate_inc_file_for_target(app ${CMAKE_CURRENT_BINARY_DIR}/descriptor.json
                                 ${CMAKE_CURRENT_BINARY_DIR}/descriptor.inc --format=literal)
    target_include_directories(app PRIVATE ${CMAKE_CURRENT_BINARY_DIR})
    target_sources(app PRIVATE src/zeroshift/studio_descriptor.c)
  endif()
endif()

# Right-central build: relay the right half's battery and host profile to the left OLED.
if(CONFIG_ZMK_SPLIT_RELAY_EVENT AND SNIPPET MATCHES "polaris-rc-(left|right)")
  target_sources(app PRIVATE src/zeroshift/central_status_relay.c)
endif()

if(CONFIG_ZMK_STUDIO_RPC AND SNIPPET MATCHES "polaris-sim-left")
  target_sources(app PRIVATE tests/renode/uart_endpoint.c)
endif()

if(CONFIG_ZMK_ZEROSHIFT AND (CONFIG_SHIELD_Polaris_L_Base OR CONFIG_SHIELD_Polaris_R_Base) AND NOT CONFIG_ZMK_SETTINGS_RESET_ON_START)
  zephyr_linker_sources(ROM_START SORT_KEY 0x2volume src/uf2_volume_id.ld)
endif()

# Let the CDC workqueue drain its FIFO before Studio retries a short write.
if(CONFIG_ZMK_STUDIO_TRANSPORT_UART AND CONFIG_UART_INTERRUPT_DRIVEN AND CONFIG_ZMK_ZEROSHIFT)
  function(polaris_patch_studio_uart)
    get_target_property(sources app SOURCES)
    set(original "${APPLICATION_SOURCE_DIR}/src/studio/uart_rpc_transport.c")
    list(FIND sources "${original}" index)
    if(index EQUAL -1)
      message(FATAL_ERROR "Polaris Studio UART source not found")
    endif()
    file(READ "${original}" code)
    foreach(anchor "if (claim_len == 0) {\n                continue;" "ring_buf_get_finish(tx_buf, MAX(sent, 0));")
      string(FIND "${code}" "${anchor}" pos)
      if(pos EQUAL -1)
        message(FATAL_ERROR "Review Polaris Studio UART patch against the pinned ZMK source")
      endif()
    endforeach()
    string(REPLACE "if (claim_len == 0) {\n                continue;"
                   "if (claim_len == 0) {\n                break;" code "${code}")
    string(REPLACE "ring_buf_get_finish(tx_buf, MAX(sent, 0));"
                   "ring_buf_get_finish(tx_buf, MAX(sent, 0));\n            if (sent < (int)claim_len) {\n                break;\n            }" code "${code}")
    set(patched "${CMAKE_CURRENT_BINARY_DIR}/polaris_studio_uart.c")
    file(WRITE "${patched}" "${code}")
    list(REMOVE_AT sources ${index})
    list(APPEND sources "${patched}")
    set_property(TARGET app PROPERTY SOURCES "${sources}")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${original}")
  endfunction()
  cmake_language(DEFER DIRECTORY "${APPLICATION_SOURCE_DIR}" CALL polaris_patch_studio_uart)
endif()

if(SNIPPET MATCHES "polaris-module-debug")
  target_compile_definitions(app PRIVATE POLARIS_MODULE_DEBUG=1)
  target_sources(app PRIVATE src/zeroshift/module_debug.c)
endif()

# The pinned split central uses zero as both a valid input ID and an unset marker.
if(CONFIG_ZMK_ZEROSHIFT AND CONFIG_ZMK_SPLIT_ROLE_CENTRAL AND CONFIG_ZMK_INPUT_SPLIT AND CONFIG_ZMK_SPLIT_BLE)
  function(polaris_patch_split_input)
    set(dir "${APPLICATION_SOURCE_DIR}/src/split/bluetooth")
    set(original "${dir}/central.c")
    set(patched "${CMAKE_CURRENT_BINARY_DIR}/polaris_split_central.c")
    get_target_property(sources app SOURCES)
    list(FIND sources "${original}" index)
    if(index EQUAL -1)
      message(FATAL_ERROR "Polaris split input source not found")
    endif()
    file(READ "${original}" code)
    macro(replace_split_fragment before after)
      string(FIND "${code}" "${before}" pos)
      if(pos EQUAL -1)
        message(FATAL_ERROR "Review split input ID patch against pinned ZMK")
      endif()
      string(REPLACE "${before}" "${after}" code "${code}")
    endmacro()
    replace_split_fragment("uint8_t reg;\n};" "uint8_t reg;\n    bool reg_known;\n};")
    replace_split_fragment("!peripheral_input_slots[i].reg);" "!peripheral_input_slots[i].reg_known);")
    replace_split_fragment("peripheral_input_slots[i].reg = 0;" "peripheral_input_slots[i].reg_known = false;")
    replace_split_fragment("input_slot->reg = cpf->description;" "input_slot->reg = cpf->description;\n                input_slot->reg_known = true;")
    replace_split_fragment("zmk_input_split_peripheral_disconnected(peripheral_input_slots[i].reg);"
                           "if (peripheral_input_slots[i].reg_known) {\n                zmk_input_split_peripheral_disconnected(peripheral_input_slots[i].reg);\n            }")
    # One ATT reply can hold several attributes. When switching queries, stop
    # parsing the old reply before its next attribute reaches the new handler.
    replace_split_fragment("switch (params->type) {"
                           "const uint8_t original_type = params->type;\n    const struct bt_uuid *original_uuid = params->uuid;\n    switch (params->type) {")
    replace_split_fragment("    bool subscribed = slot->run_behavior_handle"
[=[    if (params->type != original_type || params->uuid != original_uuid) {
        int err = bt_gatt_discover(conn, params);
        if (err) {
            LOG_ERR("Failed to continue split discovery: %d", err);
        }
        return BT_GATT_ITER_STOP;
    }

    bool subscribed = slot->run_behavior_handle]=])
    file(WRITE "${patched}" "${code}")
    list(REMOVE_AT sources ${index})
    list(APPEND sources "${patched}")
    set_property(TARGET app PROPERTY SOURCES "${sources}")
    set_source_files_properties("${patched}" PROPERTIES INCLUDE_DIRECTORIES "${dir}")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${original}")
  endfunction()
  cmake_language(DEFER DIRECTORY "${APPLICATION_SOURCE_DIR}" CALL polaris_patch_split_input)
endif()

if(SNIPPET MATCHES "polaris-display")
  target_compile_definitions(app PRIVATE POLARIS_SELECTABLE_DISPLAY=1)
  target_sources(app PRIVATE src/zeroshift/display.c)
  # Start the existing display queue for widget listeners in both modes. Only
  # schedule OLED work once its connector and LVGL have been initialized.
  function(polaris_select_display)
    set(dir "${APPLICATION_SOURCE_DIR}/src/display")
    set(original "${dir}/main.c")
    get_target_property(sources app SOURCES)
    list(FIND sources "${original}" index)
    file(READ "${original}" code)
    set(anchor "k_work_submit_to_queue(zmk_display_work_q(), &init_work);")
    if(index EQUAL -1 OR NOT code MATCHES "if \\(display == NULL\\)" )
      message(FATAL_ERROR "Review Polaris display selection against pinned ZMK")
    endif()
    string(FIND "${code}" "${anchor}" pos)
    if(pos EQUAL -1)
      message(FATAL_ERROR "Cannot locate ZMK display initialization")
    endif()
    string(REPLACE "${anchor}" "if (polaris_prepare_display()) { ${anchor} }" code "${code}")
    string(REPLACE "if (display == NULL)" "if (!initialized)" code "${code}")
    set(patched "${CMAKE_CURRENT_BINARY_DIR}/polaris_display_main.c")
    file(WRITE "${patched}" "extern int polaris_prepare_display(void);\n${code}")
    list(REMOVE_AT sources ${index})
    list(APPEND sources "${patched}")
    set_property(TARGET app PROPERTY SOURCES "${sources}")
    set_source_files_properties("${patched}" PROPERTIES INCLUDE_DIRECTORIES "${dir}")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${original}")
  endfunction()
  cmake_language(DEFER DIRECTORY "${APPLICATION_SOURCE_DIR}" CALL polaris_select_display)
endif()
