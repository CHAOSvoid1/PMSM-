# Additional clean files
cmake_minimum_required(VERSION 3.16)

if("${CONFIG}" STREQUAL "" OR "${CONFIG}" STREQUAL "debug_GCC_STM32C593RET6")
  file(REMOVE_RECURSE
  "DM_MC01_V2.elf"
  "DM_MC01_V2.map"
  )
endif()
