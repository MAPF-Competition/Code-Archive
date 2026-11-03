
set_property(GLOBAL PROPERTY USE_FOLDERS ON)

function(vs_organize_sources)
    cmake_parse_arguments(PARSE_ARGV 0 arg "" "VS_GROUP;TARGET" "")
    
    if(NOT DEFINED arg_VS_GROUP)
        message(FATAL_ERROR "VS_GROUP not specified")
    endif()
    
    if(NOT DEFINED arg_TARGET)
        message(FATAL_ERROR "TARGET not specified")
    endif()
    
    set_target_properties(${arg_TARGET} PROPERTIES FOLDER ${arg_VS_GROUP})
    
    get_target_property(SOURCE_FILES ${arg_TARGET} SOURCES)
    get_target_property(SOURCE_DIR ${arg_TARGET} SOURCE_DIR)
    source_group(TREE ${SOURCE_DIR} FILES ${SOURCE_FILES})
endfunction()