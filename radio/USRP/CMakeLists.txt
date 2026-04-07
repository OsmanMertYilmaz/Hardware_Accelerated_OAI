cmake_minimum_required(VERSION 3.14)
project(oai_usrpdevif)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_definitions(-D_GLIBCXX_USE_CXX11_ABI=1)

find_package(UHD REQUIRED)

find_library(GNURADIO_TUTORIAL_LIB
  NAMES gnuradio-tutorial
  PATHS $ENV{HOME}/RfNoC_Project/rfnoc_ws/rfnoc-tutorial/build/lib
  REQUIRED
)

add_library(oai_usrpdevif SHARED
  usrp_lib.cpp
  rfnoc_interface.cpp
  rfnoc_coding.cpp
)

target_include_directories(oai_usrpdevif PRIVATE
  ${UHD_INCLUDE_DIRS}
  ${CMAKE_CURRENT_SOURCE_DIR}
  $ENV{HOME}/RfNoC_Project/rfnoc_ws/rfnoc-tutorial/include
  $ENV{HOME}/RfNoC_Project/rfnoc_ws/rfnoc-tutorial/include/tutorial
  /usr/include/python3.10
)


target_link_libraries(oai_usrpdevif PRIVATE
  ${UHD_LIBRARIES}               
  ${GNURADIO_TUTORIAL_LIB}
  UTIL
  ${Boost_LIBRARIES}
)

target_link_directories(oai_usrpdevif PRIVATE
    ${UHD_LIBRARY_DIRS}
    $ENV{HOME}/RfNoC_Project/rfnoc_ws/rfnoc-tutorial/build/lib
    /usr/local/lib
    /usr/lib/x86_64-linux-gnu  
)

set_target_properties(oai_usrpdevif PROPERTIES
  LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}
)

add_custom_command(TARGET oai_usrpdevif POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E create_symlink
    liboai_usrpdevif.so liboai_device.so
  WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
)

message(STATUS "UHD_LIBRARIES: ${UHD_LIBRARIES}")
