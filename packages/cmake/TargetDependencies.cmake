# Link a target against packages already located with find_package().
#
#   drqp_target_dependencies(<target> [PUBLIC|PRIVATE|INTERFACE] <package>...)
#
# ament_cmake no longer provides ament_target_dependencies(), and its replacement,
# target_link_libraries(<target> ${<package>_TARGETS}), needs one line per package.
# This keeps the "link everything package.xml declares" call the packages rely on.
# A package that exports modern CMake targets is linked through <package>_TARGETS;
# one that only sets the classic variables contributes <package>_INCLUDE_DIRS and
# <package>_LIBRARIES. A package that provides neither (a metapackage such as
# ros2_control) contributes nothing.
function(drqp_target_dependencies target)
  set(scope "")
  set(packages ${ARGN})
  if(ARGN)
    list(GET ARGN 0 first_argument)
    if(first_argument MATCHES "^(PUBLIC|PRIVATE|INTERFACE)$")
      set(scope ${first_argument})
      list(REMOVE_AT packages 0)
    endif()
  endif()

  foreach(package IN LISTS packages)
    if(NOT ${package}_FOUND)
      message(FATAL_ERROR
        "drqp_target_dependencies() called with '${package}', "
        "which find_package() has not located")
    endif()

    if(${package}_TARGETS)
      target_link_libraries(${target} ${scope} ${${package}_TARGETS})
    else()
      if(${package}_INCLUDE_DIRS)
        if(scope)
          target_include_directories(${target} SYSTEM ${scope} ${${package}_INCLUDE_DIRS})
        else()
          target_include_directories(${target} SYSTEM PUBLIC ${${package}_INCLUDE_DIRS})
        endif()
      endif()
      if(${package}_LIBRARIES)
        target_link_libraries(${target} ${scope} ${${package}_LIBRARIES})
      endif()
    endif()
  endforeach()
endfunction()
