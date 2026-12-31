cmake_minimum_required(VERSION 3.22.1)

# ===================================================================
#      PROJECT SETUP
# ===================================================================
project(flexiv_ddk VERSION 2.2)

# Configure build type
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "CMake build type" FORCE)
endif()
set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS "Release" "Debug" "RelWithDebInfo")

# Select the prebuilt library for this platform. DDK is shipped as a self-contained shared library:
# every thirdparty dependency (zenoh, spdlog, flexiv_base) is statically embedded and its symbols are
# hidden, so consumers do not need to install or link any of them.
message("OS: ${CMAKE_SYSTEM_NAME}")
message("Processor: ${CMAKE_SYSTEM_PROCESSOR}")
set(DDK_RUNTIME_LIB "")
if(${CMAKE_SYSTEM_NAME} MATCHES "Linux")
  if(${CMAKE_SYSTEM_PROCESSOR} MATCHES "x86_64")
    set(DDK_LIB "libflexiv_ddk.x86_64-linux-gnu.so")
  elseif(${CMAKE_SYSTEM_PROCESSOR} MATCHES "aarch64")
    set(DDK_LIB "libflexiv_ddk.aarch64-linux-gnu.so")
  else()
    message(FATAL_ERROR "Linux with ${CMAKE_SYSTEM_PROCESSOR} processor is currently not supported.")
  endif()
elseif(${CMAKE_SYSTEM_NAME} MATCHES "Windows")
  if(${CMAKE_SYSTEM_PROCESSOR} MATCHES "AMD64")
    # Linking a DLL needs two files: the import library (.lib, at link time) and the DLL itself
    # (.dll, at runtime). DDK_LIB names the .lib; DDK_RUNTIME_LIB names the .dll.
    set(DDK_LIB "flexiv_ddk.win_amd64.lib")
    set(DDK_RUNTIME_LIB "flexiv_ddk.win_amd64.dll")
  else()
    message(FATAL_ERROR "Windows with ${CMAKE_SYSTEM_PROCESSOR} processor is currently not supported.")
  endif()
else()
  message(FATAL_ERROR "${CMAKE_SYSTEM_NAME} is currently not supported.")
endif()

# Download a release asset into the build directory, verified against lib/<name>.sha256
function(ddk_download_release_asset asset_name)
  file(READ ${CMAKE_CURRENT_SOURCE_DIR}/lib/${asset_name}.sha256 expected_hash_raw)
  string(STRIP "${expected_hash_raw}" expected_hash)
  string(LENGTH "${expected_hash}" hash_len)
  if(NOT hash_len EQUAL 64)
    message(FATAL_ERROR "Invalid SHA256 hash length: ${hash_len}. Expected 64. Value: '${expected_hash}'")
  endif()
  set(asset_url https://github.com/flexivrobotics/flexiv_ddk/releases/download/v2.2/${asset_name})
  message(STATUS "Downloading ${asset_url} ...")
  file(DOWNLOAD ${asset_url} ${CMAKE_CURRENT_BINARY_DIR}/${asset_name}
       SHOW_PROGRESS
       TLS_VERIFY ON
       EXPECTED_HASH SHA256=${expected_hash}
       STATUS status)
  list(GET status 0 code)
  if(code EQUAL 0)
    message(STATUS "Download finished: ${asset_name}")
  else()
    message(FATAL_ERROR "Download failed: ${status}")
  endif()
endfunction()

ddk_download_release_asset(${DDK_LIB})
if(DDK_RUNTIME_LIB)
  ddk_download_release_asset(${DDK_RUNTIME_LIB})
endif()

# ===================================================================
#      PROJECT DEPENDENCIES
# ===================================================================
# Threads
set(THREADS_PREFER_PTHREAD_FLAG ON)
find_package(Threads REQUIRED)
if(Threads_FOUND)
  message(STATUS "Found Threads: HAVE_PTHREAD = ${THREADS_HAVE_PTHREAD_ARG}")
endif()

# ===================================================================
#      INSTALL C++ LIBRARY
# ===================================================================
# Create shared library target with dummy source. The dummy output is replaced at install time by
# the downloaded prebuilt shared library (see FlexivInstallLibrary).
add_library(${PROJECT_NAME} SHARED ${CMAKE_CURRENT_SOURCE_DIR}/lib/dummy.cpp)

# Create an alias of the target with flexiv namespace
add_library(flexiv::${PROJECT_NAME} ALIAS ${PROJECT_NAME})

# Set include directories
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# Link to dependencies
target_link_libraries(${PROJECT_NAME} PUBLIC
  Threads::Threads
)

# Use moderate compiler warning option
if(CMAKE_HOST_UNIX)
  target_compile_options(${PROJECT_NAME} PUBLIC -Wall -Wextra)
else()
  target_compile_options(${PROJECT_NAME} PUBLIC /W1)
endif()

# Install the library
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/FlexivInstallLibrary.cmake)
FlexivInstallLibrary()