set(target_name sdk-test)

file(
	GLOB private_sources
    CONFIGURE_DEPENDS
    common.hpp
    test.cpp
)

add_executable(${target_name} )

target_sources(
    ${target_name} 
    PRIVATE ${private_sources}
)


target_link_libraries(
    ${target_name}
    PRIVATE
    Threads::Threads
	${OPENCV_LIBS}
    offline-sdk
)


set_target_properties(${target_name}
    PROPERTIES
    CXX_STANDARD 20
    CXX_STANDARD_REQUIRED ON
)
add_test(NAME ${target_name} COMMAND ${target_name})