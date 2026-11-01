# ROS 2 Humble and LibTorch must use the same C++11 ABI. CPU-only is the
# default so an accidental CUDA archive fails before Caffe2 looks for nvcc.
option(UNITREE_CPU_ONLY "Require a LibTorch distribution without CUDA" ON)
set(LIBTORCH_ROOT "" CACHE PATH "LibTorch directory containing include, lib and share")

if(NOT LIBTORCH_ROOT AND DEFINED ENV{LIBTORCH_ROOT})
    set(LIBTORCH_ROOT "$ENV{LIBTORCH_ROOT}" CACHE PATH "LibTorch root" FORCE)
endif()
if(NOT LIBTORCH_ROOT AND Torch_DIR AND EXISTS "${Torch_DIR}/TorchConfig.cmake")
    get_filename_component(LIBTORCH_ROOT "${Torch_DIR}/../../.." ABSOLUTE)
endif()
if(NOT LIBTORCH_ROOT)
    get_filename_component(_unitree_workspace "${CMAKE_CURRENT_LIST_DIR}/../../../../.." ABSOLUTE)
    if(EXISTS "${_unitree_workspace}/.deps/libtorch-cpu-2.3.0/share/cmake/Torch/TorchConfig.cmake")
        set(LIBTORCH_ROOT "${_unitree_workspace}/.deps/libtorch-cpu-2.3.0")
    endif()
endif()
if(NOT EXISTS "${LIBTORCH_ROOT}/share/cmake/Torch/TorchConfig.cmake")
    message(FATAL_ERROR
        "LibTorch was not found. Run bash scripts/install_libtorch_cpu.sh from the workspace, "
        "or pass -DLIBTORCH_ROOT=/absolute/path/to/libtorch (C++11 ABI).")
endif()
get_filename_component(LIBTORCH_ROOT "${LIBTORCH_ROOT}" REALPATH)
set(LIBTORCH_ROOT "${LIBTORCH_ROOT}" CACHE PATH "LibTorch root" FORCE)

file(GLOB _unitree_cuda_libraries "${LIBTORCH_ROOT}/lib/*torch_cuda*" "${LIBTORCH_ROOT}/lib/*c10_cuda*")
if(UNITREE_CPU_ONLY AND _unitree_cuda_libraries)
    message(FATAL_ERROR
        "UNITREE_CPU_ONLY=ON but LIBTORCH_ROOT contains CUDA libraries: ${LIBTORCH_ROOT}. "
        "Select CPU LibTorch, or explicitly use -DUNITREE_CPU_ONLY=OFF for a CUDA build.")
endif()

# Keep Torch and its Caffe2 config in the selected distribution. Use a clean
# cache when switching distributions. Never rewrite ABI=0 flags to ABI=1.
set(Torch_DIR "${LIBTORCH_ROOT}/share/cmake/Torch" CACHE PATH "Torch config" FORCE)
set(Caffe2_DIR "${LIBTORCH_ROOT}/share/cmake/Caffe2" CACHE PATH "Caffe2 config" FORCE)
find_package(Torch REQUIRED CONFIG PATHS "${Torch_DIR}" NO_DEFAULT_PATH)
if(UNITREE_CPU_ONLY AND (TARGET torch_cuda OR TARGET c10_cuda OR CAFFE2_USE_CUDA))
    message(FATAL_ERROR "The selected Torch configuration enables CUDA; use a fresh CPU build directory.")
endif()
if(TORCH_CXX_FLAGS MATCHES "_GLIBCXX_USE_CXX11_ABI=0")
    message(FATAL_ERROR "This LibTorch uses the old C++ ABI. Download the cxx11-abi distribution for ROS 2 Humble.")
endif()
separate_arguments(UNITREE_TORCH_COMPILE_OPTIONS NATIVE_COMMAND "${TORCH_CXX_FLAGS}")
message(STATUS "unitree_guide: LibTorch ${Torch_VERSION}, root=${LIBTORCH_ROOT}, CPU_ONLY=${UNITREE_CPU_ONLY}")
