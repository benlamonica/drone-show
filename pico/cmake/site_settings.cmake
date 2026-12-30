# Wi-Fi and caster settings. They come from environment variables, so that no
# password is written in this repository:
#
#   RTKPICO_WIFI_SSID   RTKPICO_WIFI_PASSWORD
#   RTKPICO_NTRIP_HOST  RTKPICO_NTRIP_PORT  RTKPICO_NTRIP_MOUNT
#   RTKPICO_NTRIP_USER  RTKPICO_NTRIP_PASSWORD
#   RTKPICO_MAV_SERVER_HOST
#
# They are read when CMake configures and remembered in the build directory, so
# a later build from a shell without them still works. Run the cmake -S command
# again after changing one. -D<name>=<value> also works for one not in the
# environment.
#
# Firmware gets them from site_config.h, generated in the build directory. The
# build directory and the firmware images therefore contain the passwords.
set(SITE_DEFINES "")
foreach(v WIFI_SSID WIFI_PASSWORD NTRIP_HOST NTRIP_PORT NTRIP_MOUNT NTRIP_USER
          NTRIP_PASSWORD MAV_SERVER_HOST)
  if(NOT "$ENV{RTKPICO_${v}}" STREQUAL "")
    set(RTKPICO_${v} "$ENV{RTKPICO_${v}}" CACHE STRING "Site setting" FORCE)
  endif()
  if(NOT "${RTKPICO_${v}}" STREQUAL "")
    if(v STREQUAL "NTRIP_PORT")
      string(APPEND SITE_DEFINES "#define ${v} ${RTKPICO_${v}}\n")
    else()
      string(REPLACE "\\" "\\\\" _s "${RTKPICO_${v}}")
      string(REPLACE "\"" "\\\"" _s "${_s}")
      string(APPEND SITE_DEFINES "#define ${v} \"${_s}\"\n")
    endif()
  endif()
endforeach()
configure_file(${CMAKE_CURRENT_LIST_DIR}/site_config.h.in
               ${CMAKE_CURRENT_BINARY_DIR}/site/site_config.h @ONLY)

# HAVE_WIFI: a network to join. Targets that need one are skipped without it.
set(HAVE_WIFI OFF)
if(NOT "${RTKPICO_WIFI_SSID}" STREQUAL "" AND NOT "${RTKPICO_WIFI_PASSWORD}" STREQUAL "")
  set(HAVE_WIFI ON)
else()
  message(STATUS "No Wi-Fi firmware: set RTKPICO_WIFI_SSID and RTKPICO_WIFI_PASSWORD in the environment")
endif()

function(site_settings target)
  target_include_directories(${target} PRIVATE ${CMAKE_CURRENT_BINARY_DIR}/site)
endfunction()
