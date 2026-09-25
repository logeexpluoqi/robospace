file(GLOB_RECURSE ROBOSPACE_SRC
    ${CMAKE_CURRENT_SOURCE_DIR}/*.h
    ${CMAKE_CURRENT_SOURCE_DIR}/*.hpp
)

set_source_files_properties(${ROBOSPACE_SRC}  PROPERTIES LANGUAGE CXX)

add_library(robospace INTERFACE)

target_sources(robospace INTERFACE ${ROBOSPACE_SRC})

target_include_directories(robospace INTERFACE
    # enables #include "robokinematic.hpp"
    ${CMAKE_CURRENT_SOURCE_DIR}
    # enables #include "robospace/robokinematic.hpp" (style used by the app and DBG)
    ${CMAKE_CURRENT_SOURCE_DIR}/..
    # the library depends on Eigen, shipped inside the 3rd directory
    ${CMAKE_CURRENT_SOURCE_DIR}/../3rd
)
