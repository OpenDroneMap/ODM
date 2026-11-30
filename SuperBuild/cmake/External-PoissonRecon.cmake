set(_proj_name poissonrecon)
set(_SB_BINARY_DIR "${SB_BINARY_DIR}/${_proj_name}")
set(_SB_SOURCE_DIR "${SB_SOURCE_DIR}/${_proj_name}")

# PoissonRecon has no CMake build: MSBuild drives its project file on Windows and make its
# Makefile elsewhere.
if (WIN32)
    find_program(MSBUILD_EXECUTABLE msbuild REQUIRED)
    if(NOT CMAKE_VS_PLATFORM_TOOLSET)
        set(CMAKE_VS_PLATFORM_TOOLSET "v143")
    endif()
    if(NOT CMAKE_VS_WINDOWS_TARGET_PLATFORM_VERSION)
        if(DEFINED ENV{WindowsSDKVersion})
            string(STRIP "$ENV{WindowsSDKVersion}" _poisson_sdk_ver)
            string(REGEX REPLACE "\\\\+$" "" _poisson_sdk_ver "${_poisson_sdk_ver}")
            set(CMAKE_VS_WINDOWS_TARGET_PLATFORM_VERSION "${_poisson_sdk_ver}")
        else()
            file(GLOB _poisson_sdk_dirs "C:/Program Files (x86)/Windows Kits/10/Include/10.0.*")
            list(SORT _poisson_sdk_dirs)
            list(REVERSE _poisson_sdk_dirs)
            if(_poisson_sdk_dirs)
                get_filename_component(_poisson_sdk_ver "${_poisson_sdk_dirs}" NAME)
                set(CMAKE_VS_WINDOWS_TARGET_PLATFORM_VERSION "${_poisson_sdk_ver}")
            endif()
        endif()
    endif()
    if(NOT CMAKE_VS_WINDOWS_TARGET_PLATFORM_VERSION)
        message(FATAL_ERROR "Windows SDK version not found. Run builds from pixi shell after MSVC activation, or set CMAKE_VS_WINDOWS_TARGET_PLATFORM_VERSION.")
    endif()
    set(POISSON_BUILD_CMD
        "${MSBUILD_EXECUTABLE}"
        "${_SB_SOURCE_DIR}/PoissonRecon.vcxproj"
        "/p:configuration=${CMAKE_BUILD_TYPE}"
        "/p:Platform=x64"
        "/p:PlatformToolset=${CMAKE_VS_PLATFORM_TOOLSET}"
        "/p:WindowsTargetPlatformVersion=${CMAKE_VS_WINDOWS_TARGET_PLATFORM_VERSION}")
    set(POISSON_BIN_PATH "x64/${CMAKE_BUILD_TYPE}/PoissonRecon.exe")
else()
    include(ProcessorCount)
    if(DEFINED ENV{CMAKE_BUILD_PARALLEL_LEVEL})
        set(_poisson_jobs $ENV{CMAKE_BUILD_PARALLEL_LEVEL})
    else()
        ProcessorCount(_poisson_jobs)
    endif()
    # Inherit pixi/conda compiler flags (LDFLAGS for -ljpeg, etc.) from the shell environment.
    set(POISSON_BUILD_CMD bash -lc "make -j${_poisson_jobs} poissonrecon")
    set(POISSON_BIN_PATH "Linux/PoissonRecon")
    if (APPLE)
        set(POISSON_BUILD_CMD bash -lc "make -j${_poisson_jobs} -f Makefile.macos poissonrecon COMPILER=${CMAKE_CXX_COMPILER} CONDA_PREFIX=$ENV{CONDA_PREFIX}")
    endif()
endif()

ExternalProject_Add(${_proj_name}
  PREFIX            ${_SB_BINARY_DIR}
  TMP_DIR           ${_SB_BINARY_DIR}/tmp
  STAMP_DIR         ${_SB_BINARY_DIR}/stamp
  #--Download step--------------
  DOWNLOAD_DIR      ${SB_DOWNLOAD_DIR}
  GIT_REPOSITORY    https://github.com/OpenDroneMap/PoissonRecon
  GIT_TAG           97caa6d34d1b05b59888bed019dea89ced74445e
  #--Update/Patch step----------
  UPDATE_COMMAND    ""
  PATCH_COMMAND     ${CMAKE_COMMAND} -P ${SB_ROOT_DIR}/cmake/apply-patch.cmake
                        ${SB_ROOT_DIR}/cmake/poissonrecon-sparsematrix-rows.patch
                        ${SB_ROOT_DIR}/cmake/poissonrecon-zlib-byte.patch
                        ${SB_ROOT_DIR}/cmake/poissonrecon-png-mac.patch
                        ${SB_ROOT_DIR}/cmake/poissonrecon-macos-makefile.patch
  #--Configure step-------------
  SOURCE_DIR        ${_SB_SOURCE_DIR}
  CONFIGURE_COMMAND ""
  #--Build step-----------------
  BUILD_IN_SOURCE   1
  BUILD_COMMAND     ${POISSON_BUILD_CMD}
  #--Install step---------------
  INSTALL_COMMAND   ${CMAKE_COMMAND} -E copy ${_SB_SOURCE_DIR}/Bin/${POISSON_BIN_PATH} ${SB_INSTALL_DIR}/bin
  #--Output logging-------------
  LOG_DOWNLOAD      OFF
  LOG_CONFIGURE     OFF
  LOG_BUILD         OFF
)
