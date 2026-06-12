# tinyxml2Config.cmake
# Provides tinyxml2::tinyxml2 target from system-installed libtinyxml2-dev
# (Ubuntu's libtinyxml2-dev does not ship a cmake config file)

find_library(tinyxml2_LIBRARY NAMES tinyxml2
  PATHS /usr/lib/x86_64-linux-gnu /usr/lib /usr/local/lib
  NO_DEFAULT_PATH)
find_path(tinyxml2_INCLUDE_DIR NAMES tinyxml2.h
  PATHS /usr/include /usr/local/include
  NO_DEFAULT_PATH)

if(NOT tinyxml2_LIBRARY OR NOT tinyxml2_INCLUDE_DIR)
  message(FATAL_ERROR "tinyxml2: system library not found. Install libtinyxml2-dev.")
endif()

if(NOT TARGET tinyxml2::tinyxml2)
  add_library(tinyxml2::tinyxml2 SHARED IMPORTED)
  set_target_properties(tinyxml2::tinyxml2 PROPERTIES
    IMPORTED_LOCATION "${tinyxml2_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES "${tinyxml2_INCLUDE_DIR}")
endif()

# Alias without namespace so libfranka can link with plain "tinyxml2"
if(NOT TARGET tinyxml2)
  add_library(tinyxml2 ALIAS tinyxml2::tinyxml2)
endif()

set(tinyxml2_FOUND TRUE)
