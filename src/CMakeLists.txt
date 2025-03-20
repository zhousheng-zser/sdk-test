set(target_name offline-sdk)
set(package_name OfflineSdk)

add_library(${target_name} SHARED)


file(
	GLOB private_sources
	CONFIGURE_DEPENDS
	include/*.hpp
	*.hpp
	*.cpp
	../cpp/dependencies/src/*.cpp
	../cpp/deepsort_bmcv/thirdparty/src/*.cpp
	../cpp/deepsort_bmcv/*.cpp
	../cpp/deepsort_bmcv/*.h
	../cpp/deepsort_bmcv/*.hpp
)

target_sources(
	${target_name}
	PRIVATE ${private_sources}
)

# ≤È’“ ImageMagick
find_package(ImageMagick REQUIRED COMPONENTS Magick++)

message("ImageMagick_INCLUDE_DIRS : ${ImageMagick_INCLUDE_DIRS}-------")
target_include_directories(${target_name} PRIVATE ${ImageMagick_INCLUDE_DIRS})
target_link_libraries(
	${target_name}
	PRIVATE
	Threads::Threads
	${OPENCV_LIBS}
	${BM_LIBS}
	${ImageMagick_LIBRARIES}
	-lavcodec 
	-lavformat 
	-lavutil
)


set_target_properties(${target_name}
	PROPERTIES
	CXX_STANDARD 20
	CXX_STANDARD_REQUIRED ON
)

if(NOT CMAKE_CXX_COMPILER_ID STREQUAL "MSVC")
	target_link_options(
		${target_name}
		PRIVATE
		LINKER:-Bsymbolic
	)

	set_target_properties(${target_name}
		PROPERTIES
		CXX_VISIBILITY_PRESET hidden
	)
endif()
