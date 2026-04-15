idf_component_register(
    SRCS "sump.c"
    INCLUDE_DIRS "include"
    REQUIRES sump_io logic_capture perfetto_trace
)
