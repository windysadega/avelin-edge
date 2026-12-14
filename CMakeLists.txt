cmake_minimum_required(VERSION 3.16)
project(avelin_edge C)
set(CMAKE_C_STANDARD 11)
add_executable(avelin_edge src/avelin_edge.c)
target_compile_options(avelin_edge PRIVATE -O2 -Wall -Wextra)
target_link_libraries(avelin_edge m)
if(NOT QNX)
  target_link_libraries(avelin_edge pthread)
endif()
# QNX SDP 8.0: configure with the QNX toolchain, e.g.
#   cmake -DCMAKE_SYSTEM_NAME=QNX -DCMAKE_C_COMPILER=qcc \
#         -DCMAKE_C_COMPILER_TARGET=gcc_ntoaarch64le ..
