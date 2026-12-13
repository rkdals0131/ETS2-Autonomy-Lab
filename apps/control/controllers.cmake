function(ets2_add_controllers root acc lcc acc_archive)
  set(a "${root}/matlab/acc/generated")
  set(l "${root}/matlab/lcc/generated")
  if(acc_archive)
    add_library(${acc} STATIC IMPORTED)
    set_target_properties(${acc} PROPERTIES IMPORTED_LOCATION "${acc_archive}")
    target_include_directories(${acc} SYSTEM INTERFACE "${a}")
  else()
    add_library(${acc} STATIC
      ${a}/ACC_Controller.cpp ${a}/ACC_Controller_data.cpp
      ${a}/rtGetInf.cpp ${a}/rtGetNaN.cpp ${a}/rt_nonfinite.cpp ${a}/coder_posix_time.c)
    target_include_directories(${acc} SYSTEM PUBLIC "${a}")
    if(MSVC)
      target_compile_options(${acc} PRIVATE /bigobj /W0)
    endif()
  endif()

  add_library(${lcc} STATIC ${l}/LCC_Controller.cpp ${l}/LCC_Controller_data.cpp)
  target_include_directories(${lcc} SYSTEM PUBLIC "${l}")
  target_link_libraries(${lcc} PUBLIC ${acc})
  # Embedded Coder emits these symbols with external linkage in both controllers.
  target_compile_definitions(${lcc} PRIVATE div_nde_s32_floor=lcc_div_nde_s32_floor
    rt_hypotd_snf=lcc_rt_hypotd_snf rt_powd_snf=lcc_rt_powd_snf)
  if(MSVC)
    target_compile_options(${lcc} PRIVATE /bigobj /W0)
  endif()
endfunction()
