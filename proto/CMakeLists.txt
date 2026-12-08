#################################
# f1tenth_msgs: our own protobuf messages
#################################
add_library(f1tenth_msgs STATIC)

protobuf_generate(
    TARGET f1tenth_msgs
    LANGUAGE cpp
    PROTOS ${CMAKE_CURRENT_SOURCE_DIR}/f1tenth_msgs.proto
    IMPORT_DIRS ${CMAKE_CURRENT_SOURCE_DIR}
    PROTOC_OUT_DIR ${CMAKE_CURRENT_BINARY_DIR}
)

target_include_directories(f1tenth_msgs PUBLIC ${CMAKE_CURRENT_BINARY_DIR})
target_link_libraries(f1tenth_msgs PUBLIC protobuf::libprotobuf)
