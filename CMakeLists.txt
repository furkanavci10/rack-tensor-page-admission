cmake_minimum_required(VERSION 3.18)
project(wire_capture LANGUAGES CXX)
add_executable(wirepack fixture/wirepack.cc)
target_compile_features(wirepack PRIVATE cxx_std_17)
target_compile_options(wirepack PRIVATE -Wall -Wextra -Wpedantic)
add_executable(command_wire fixture/command_wire.cc)
target_compile_features(command_wire PRIVATE cxx_std_17)
target_compile_options(command_wire PRIVATE -Wall -Wextra -Wpedantic)

# Deployment host tool: page reclamation over the 32-byte register frame link.
add_executable(page_reclaim
    host/page_reclaim.cc
    host/host_reclaim.cc)
target_include_directories(page_reclaim PRIVATE host)
target_compile_features(page_reclaim PRIVATE cxx_std_17)
target_compile_options(page_reclaim PRIVATE -Wall -Wextra -Wpedantic)
