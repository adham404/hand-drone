# The shared code as an ESP-IDF component (the host tests build the same files with firmware/Makefile).
idf_component_register(SRCS "src/mapping.c" "src/protocol.c" "src/fusion.c" "src/link_logic.c"
                       INCLUDE_DIRS "include")
