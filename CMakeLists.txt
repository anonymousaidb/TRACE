cmake_minimum_required(VERSION 3.22.1)
project(TSDMP)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# add_compile_options(
#         -mavx512f 
#         -mavx2 
#         -msse 
#         -ffast-math 
#         -mfma 
#         -march=native 
#         -fno-math-errno 
#         # -fmax-include-depth=100 
#         -fmax-errors=10)


add_compile_options(-mavx512f -march=native -mavx2 -msse -ffast-math -mfma -funroll-loops -ftree-vectorize -Ofast 
-fno-math-errno -fmax-errors=10)

#set(CMAKE_EXE_LINKER_FLAGS "-static-libgcc -static-libstdc++ -static")

set(CMAKE_FIND_LIBRARY_SUFFIXES .a)  # 指定静态库后缀


# set(LIBPQXX_PATH "/media/redamancyguy/Ext4/db_env/libpqxx-6.4.5")
set(LIBPQXX_PATH "/home/XXXX/libpqxx-6.4.5")
list(FIND CMAKE_PREFIX_PATH "${LIBPQXX_PATH}/build" _index)
if(_index EQUAL -1)
    list(APPEND CMAKE_PREFIX_PATH "${LIBPQXX_PATH}/build")
endif()

find_package(Boost REQUIRED)
find_package(libpqxx REQUIRED)
find_package(PostgreSQL REQUIRED)

include_directories(${LIBPQXX_PATH}/build/include)
link_directories(${LIBPQXX_PATH}/build/src)

add_executable(TSDMP
        main.cpp
        parameter.cpp
        OctreeNode.cpp DB_structure.cpp
        DSTdata.cpp OutOfCore.cpp
        kNN.cpp
        OutOfCore.cpp
        query.cpp
        Range.cpp
        similarity.cpp
        Trajectory.cpp
        Oktree-Index.cpp
)

set_target_properties(TSDMP PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "../"
)

target_link_libraries(TSDMP
        boost_thread
#        pqxx
        "${LIBPQXX_PATH}/build/src/libpqxx.a"
        pq
        stdc++fs
)
target_compile_options(TSDMP PRIVATE
    "$<$<CONFIG:Debug>:-g>"
    "$<$<CONFIG:Release>:-O3>"
)


add_executable(TSDMP_zj
        main_zj.cpp
        parameter.cpp
        OctreeNode.cpp DB_structure.cpp
        DSTdata.cpp OutOfCore.cpp
        kNN.cpp
        OutOfCore.cpp
        query.cpp
        Range.cpp
        similarity.cpp
        Trajectory.cpp
        Oktree-Index.cpp
)

set_target_properties(TSDMP_zj PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "../"
)

target_link_libraries(TSDMP_zj
        boost_thread
#        pqxx
        "${LIBPQXX_PATH}/build/src/libpqxx.a"
        pq
        stdc++fs
)
target_compile_options(TSDMP_zj PRIVATE
    "$<$<CONFIG:Debug>:-g>"
    "$<$<CONFIG:Release>:-O3>"
)



add_executable(generate_data
        generate_data.cpp
)
set_target_properties(generate_data PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "../"
)