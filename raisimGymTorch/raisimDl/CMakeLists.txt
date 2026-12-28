cmake_minimum_required(VERSION 3.24)

# Override for cross-compilation or builders without a visible GPU.
if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES AND NOT DEFINED ENV{CUDAARCHS})
    set(CMAKE_CUDA_ARCHITECTURES native)
endif()
project(raisimDl LANGUAGES CXX)

if(NOT CMAKE_CUDA_COMPILER AND NOT DEFINED ENV{CUDACXX})
    find_program(CMAKE_CUDA_COMPILER nvcc
        HINTS "${CUDAToolkit_ROOT}" ENV CUDA_HOME ENV CUDAToolkit_ROOT
        PATHS /usr/local/cuda PATH_SUFFIXES bin)
endif()
enable_language(CUDA)
find_package(CUDAToolkit REQUIRED)
find_package(Python 3.10 REQUIRED COMPONENTS Interpreter)

# Keep the importable package entirely in the build tree.
set(package_dir "${CMAKE_CURRENT_BINARY_DIR}/python/raisim_dl")
set(package_files
    __init__.py backend.py optimizer.py residual_norm.py short_attention.py
    train_compiler.py train_gradients.py train_linear.py)
foreach(module IN LISTS package_files)
    configure_file("python/raisim_dl/${module}" "${package_dir}/${module}" COPYONLY)
endforeach()

add_library(raisimDl MODULE src/native.cu src/bgrad.cuh src/update.cuh)
target_link_libraries(raisimDl PRIVATE CUDA::cublasLt)
set_target_properties(raisimDl PROPERTIES
    CUDA_STANDARD 17
    CUDA_STANDARD_REQUIRED YES
    CUDA_RUNTIME_LIBRARY Shared
    PREFIX ""
    OUTPUT_NAME "_native"
    LIBRARY_OUTPUT_DIRECTORY "$<1:${package_dir}>"
    INSTALL_RPATH_USE_LINK_PATH YES
)

# A relative destination keeps --prefix usable for virtual environments.
set(RAISIMDL_INSTALL_DIR "lib/python${Python_VERSION_MAJOR}.${Python_VERSION_MINOR}/site-packages"
    CACHE STRING "Python package destination relative to the installation prefix")
set(destination "${RAISIMDL_INSTALL_DIR}/raisim_dl")
install(TARGETS raisimDl LIBRARY DESTINATION "${destination}")
foreach(module IN LISTS package_files)
    install(FILES "${package_dir}/${module}" DESTINATION "${destination}")
endforeach()

include(CTest)
if(BUILD_TESTING)
    foreach(test IN ITEMS validate_api validate validate_fusions validate_optimizer validate_actor validate_iteration)
        add_test(NAME raisimDl_${test}
            COMMAND Python::Interpreter "${CMAKE_CURRENT_SOURCE_DIR}/tests/${test}.py")
        set_tests_properties(raisimDl_${test} PROPERTIES
            ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/examples"
            RESOURCE_LOCK raisimDl_gpu)
        if(NOT test STREQUAL "validate_api")
            set_tests_properties(raisimDl_${test} PROPERTIES
                LABELS CUDA SKIP_REGULAR_EXPRESSION "CUDA device unavailable")
        endif()
    endforeach()
endif()
