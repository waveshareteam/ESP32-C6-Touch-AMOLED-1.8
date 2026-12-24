# Apply the original DIO/2 MB diagnostic settings after the board's QIO/16 MB defaults.
set(board_defaults "${CMAKE_CURRENT_SOURCE_DIR}/components/gen_bmgr_codes/board_manager.defaults")
if(EXISTS "${board_defaults}")
    set(SDKCONFIG_DEFAULTS "${board_defaults}" "sdkconfig.defaults")
endif()
