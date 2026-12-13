if(BUILD_MOTOR_UTIL)
    # Into the build directory, whatever directory cmake is run from (a relative name is
    # taken from there), since that is where the include paths below point.
    file(DOWNLOAD "https://github.com/CLIUtils/CLI11/releases/download/v2.7.2/CLI11.hpp" ${CMAKE_BINARY_DIR}/3rdparty/CLI11.hpp
        EXPECTED_HASH SHA256=ffa9a30da295c5858fb5f91f9f45771bab09471d7010a34c7c68c857a330dd76)
    file(DOWNLOAD "https://github.com/CLIUtils/CLI11/raw/v2.7.2/LICENSE" ${CMAKE_BINARY_DIR}/3rdparty/LICENSE/LICENSE-CLI11
        EXPECTED_MD5 744e78b25a90f01b35b087d9fb985ed4)
    add_library(cli11 INTERFACE)
    install(FILES ${CMAKE_BINARY_DIR}/3rdparty/LICENSE/LICENSE-CLI11 DESTINATION 
        ${CMAKE_INSTALL_DATADIR}/${CMAKE_PROJECT_NAME}/LICENSE)
    target_include_directories(cli11 SYSTEM INTERFACE ${CMAKE_BINARY_DIR}/3rdparty/)

    file(DOWNLOAD "https://github.com/nlohmann/json/releases/download/v3.11.3/json.hpp" ${CMAKE_BINARY_DIR}/3rdparty/json.hpp
        EXPECTED_MD5 30b66ababceb852ec47ecf93fd370b8d)
    file(DOWNLOAD https://github.com/nlohmann/json/raw/v3.11.3/LICENSE.MIT ${CMAKE_BINARY_DIR}/3rdparty/LICENSE/LICENSE-json
        EXPECTED_MD5 f969127d7b7ed0a8a63c2bbeae002588)
    add_library(json INTERFACE)
    install(FILES ${CMAKE_BINARY_DIR}/3rdparty/LICENSE/LICENSE-json DESTINATION 
        ${CMAKE_INSTALL_DATADIR}/${CMAKE_PROJECT_NAME}/LICENSE)
    target_include_directories(json SYSTEM INTERFACE ${CMAKE_BINARY_DIR}/3rdparty/)
endif()

if(BUILD_PYTHON_API)
    add_subdirectory(pybind11)
    install(FILES pybind11/LICENSE DESTINATION 
        ${CMAKE_INSTALL_DATADIR}/${CMAKE_PROJECT_NAME}/LICENSE
        RENAME LICENSE-pybind11)
endif()

add_library(obot-protocol obot-protocol/protocol_parser.cpp)
target_include_directories(obot-protocol PUBLIC ${PROJECT_SOURCE_DIR}/3rdparty/obot-protocol)
if(BUILD_SHARED_LIBS)
    install(TARGETS obot-protocol
        LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
        PUBLIC_HEADER DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
endif()

