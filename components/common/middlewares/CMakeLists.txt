# Component: middlewares (lib/common/middlewares)
file(GLOB SRCS "src/*.cpp" "src/*.c")
idf_component_register(
    SRCS ${SRCS}
    INCLUDE_DIRS "src"
    REQUIRES global
)