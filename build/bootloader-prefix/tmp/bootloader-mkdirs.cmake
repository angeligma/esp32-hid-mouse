# Distributed under the OSI-approved BSD 3-Clause License.  See accompanying
# file Copyright.txt or https://cmake.org/licensing for details.

cmake_minimum_required(VERSION 3.5)

file(MAKE_DIRECTORY
  "/home/anguy490/esp/esp-idf/components/bootloader/subproject"
  "/home/anguy490/cse121-lab4/lab4_3/build/bootloader"
  "/home/anguy490/cse121-lab4/lab4_3/build/bootloader-prefix"
  "/home/anguy490/cse121-lab4/lab4_3/build/bootloader-prefix/tmp"
  "/home/anguy490/cse121-lab4/lab4_3/build/bootloader-prefix/src/bootloader-stamp"
  "/home/anguy490/cse121-lab4/lab4_3/build/bootloader-prefix/src"
  "/home/anguy490/cse121-lab4/lab4_3/build/bootloader-prefix/src/bootloader-stamp"
)

set(configSubDirs )
foreach(subDir IN LISTS configSubDirs)
    file(MAKE_DIRECTORY "/home/anguy490/cse121-lab4/lab4_3/build/bootloader-prefix/src/bootloader-stamp/${subDir}")
endforeach()
if(cfgdir)
  file(MAKE_DIRECTORY "/home/anguy490/cse121-lab4/lab4_3/build/bootloader-prefix/src/bootloader-stamp${cfgdir}") # cfgdir has leading slash
endif()
