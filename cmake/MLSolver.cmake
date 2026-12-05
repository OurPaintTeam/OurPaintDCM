set(ONNXRUNTIME_ROOT "" CACHE PATH "Reduced ONNX Runtime CPU installation")
find_path(ONNXRUNTIME_INCLUDE_DIR onnxruntime_cxx_api.h
    HINTS "${ONNXRUNTIME_ROOT}/include" PATH_SUFFIXES onnxruntime REQUIRED)
find_library(ONNXRUNTIME_LIBRARY onnxruntime
    HINTS "${ONNXRUNTIME_ROOT}/lib" REQUIRED)
target_include_directories(OurPaintDCM PRIVATE "${ONNXRUNTIME_INCLUDE_DIR}")
find_package(Threads REQUIRED)
target_link_libraries(OurPaintDCM PRIVATE "${ONNXRUNTIME_LIBRARY}" Threads::Threads)

find_path(LAPACKE_INCLUDE_DIR lapacke.h)
find_library(LAPACKE_LIBRARY NAMES lapacke openblas)
if(LAPACKE_INCLUDE_DIR AND LAPACKE_LIBRARY)
    include(CMakePushCheckState)
    include(CheckCXXSymbolExists)
    cmake_push_check_state(RESET)
    set(CMAKE_REQUIRED_INCLUDES "${LAPACKE_INCLUDE_DIR}")
    set(CMAKE_REQUIRED_LIBRARIES "${LAPACKE_LIBRARY}")
    check_cxx_symbol_exists(LAPACKE_dgesdd "lapacke.h" OURPAINTDCM_HAS_LAPACKE)
    cmake_pop_check_state()
endif()
if(LAPACKE_INCLUDE_DIR AND LAPACKE_LIBRARY AND OURPAINTDCM_HAS_LAPACKE)
    target_include_directories(OurPaintDCM PRIVATE "${LAPACKE_INCLUDE_DIR}")
    target_link_libraries(OurPaintDCM PRIVATE "${LAPACKE_LIBRARY}")
    target_compile_definitions(OurPaintDCM PRIVATE OURPAINTDCM_USE_LAPACKE)
endif()

set(MODEL_FILE "${CMAKE_CURRENT_SOURCE_DIR}/models/solver_selector.ort")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${MODEL_FILE}")
file(READ "${MODEL_FILE}" MODEL_HEX HEX)
string(REGEX REPLACE "(..)" "0x\\1," MODEL_BYTES "${MODEL_HEX}")
set(MODEL_CPP "${CMAKE_CURRENT_BINARY_DIR}/SolverModelData.cpp")
file(CONFIGURE OUTPUT "${MODEL_CPP}" CONTENT
"#include <cstddef>
namespace OurPaintDCM::System {
alignas(8) extern const unsigned char solverModel[] = {@MODEL_BYTES@};
extern const std::size_t solverModelSize = sizeof(solverModel);
}
" @ONLY)
target_sources(OurPaintDCM PRIVATE "${MODEL_CPP}")
