# Distributed under the OSI-approved BSD 3-Clause License.  See accompanying
# file Copyright.txt or https://cmake.org/licensing for details.

cmake_minimum_required(VERSION 3.5)

file(MAKE_DIRECTORY
  "C:/Espressif/frameworks/esp-idf-v5.3.1/components/bootloader/subproject"
  "C:/Users/Asus/OneDrive/Documentos/Spin_coater_for_microfluidics/sexta_version_rmt_lectura_rpm/build/bootloader"
  "C:/Users/Asus/OneDrive/Documentos/Spin_coater_for_microfluidics/sexta_version_rmt_lectura_rpm/build/bootloader-prefix"
  "C:/Users/Asus/OneDrive/Documentos/Spin_coater_for_microfluidics/sexta_version_rmt_lectura_rpm/build/bootloader-prefix/tmp"
  "C:/Users/Asus/OneDrive/Documentos/Spin_coater_for_microfluidics/sexta_version_rmt_lectura_rpm/build/bootloader-prefix/src/bootloader-stamp"
  "C:/Users/Asus/OneDrive/Documentos/Spin_coater_for_microfluidics/sexta_version_rmt_lectura_rpm/build/bootloader-prefix/src"
  "C:/Users/Asus/OneDrive/Documentos/Spin_coater_for_microfluidics/sexta_version_rmt_lectura_rpm/build/bootloader-prefix/src/bootloader-stamp"
)

set(configSubDirs )
foreach(subDir IN LISTS configSubDirs)
    file(MAKE_DIRECTORY "C:/Users/Asus/OneDrive/Documentos/Spin_coater_for_microfluidics/sexta_version_rmt_lectura_rpm/build/bootloader-prefix/src/bootloader-stamp/${subDir}")
endforeach()
if(cfgdir)
  file(MAKE_DIRECTORY "C:/Users/Asus/OneDrive/Documentos/Spin_coater_for_microfluidics/sexta_version_rmt_lectura_rpm/build/bootloader-prefix/src/bootloader-stamp${cfgdir}") # cfgdir has leading slash
endif()
