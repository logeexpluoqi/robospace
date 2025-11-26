file(GLOB_RECURSE QSHELL_SOURCES
    *.c
    *.cpp
    *.h
)

add_library(qshell STATIC
    ${QSHELL_SOURCES}
)