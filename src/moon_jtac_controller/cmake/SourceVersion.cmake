# 记录构建时代码版本；配置记录日志中的 code_version 必须可追溯到构建产物，
# 不能在运行期读取工作区（那时源码可能已经被修改）。
set(MOON_JTAC_CODE_VERSION "unknown")
find_package(Git QUIET)
if(Git_FOUND)
  execute_process(
    COMMAND ${GIT_EXECUTABLE} rev-parse --short=12 HEAD
    WORKING_DIRECTORY ${PROJECT_SOURCE_DIR}
    OUTPUT_VARIABLE MOON_JTAC_GIT_COMMIT
    ERROR_QUIET
    OUTPUT_STRIP_TRAILING_WHITESPACE)
  execute_process(
    COMMAND ${GIT_EXECUTABLE} rev-parse --abbrev-ref HEAD
    WORKING_DIRECTORY ${PROJECT_SOURCE_DIR}
    OUTPUT_VARIABLE MOON_JTAC_GIT_BRANCH
    ERROR_QUIET
    OUTPUT_STRIP_TRAILING_WHITESPACE)
  execute_process(
    COMMAND ${GIT_EXECUTABLE} status --porcelain --untracked-files=no -- .
    WORKING_DIRECTORY ${PROJECT_SOURCE_DIR}
    OUTPUT_VARIABLE MOON_JTAC_GIT_STATUS
    ERROR_QUIET
    OUTPUT_STRIP_TRAILING_WHITESPACE)
  if(MOON_JTAC_GIT_COMMIT)
    set(MOON_JTAC_CODE_VERSION "${MOON_JTAC_GIT_COMMIT}")
    if(MOON_JTAC_GIT_BRANCH)
      string(APPEND MOON_JTAC_CODE_VERSION "[-${MOON_JTAC_GIT_BRANCH}]")
    endif()
    if(MOON_JTAC_GIT_STATUS)
      string(APPEND MOON_JTAC_CODE_VERSION "+dirty")
    endif()
  endif()
endif()



# git archive omits .git. The release exporter writes the exact source commit.
if(EXISTS "${moon_source}/SOURCE_VERSION")
  file(READ "${moon_source}/SOURCE_VERSION" JTAC_ARCHIVE_VERSION)
  string(STRIP "${JTAC_ARCHIVE_VERSION}" JTAC_ARCHIVE_VERSION)
  string(LENGTH "${JTAC_ARCHIVE_VERSION}" JTAC_VERSION_LENGTH)
  if(NOT JTAC_ARCHIVE_VERSION MATCHES "^[0-9a-f]+$" OR
     NOT JTAC_VERSION_LENGTH EQUAL 40)
    message(FATAL_ERROR "SOURCE_VERSION must contain the full 40-character Git commit")
  endif()
  set(MOON_JTAC_CODE_VERSION "${JTAC_ARCHIVE_VERSION}")
endif()
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/JTAC_SOURCE_VERSION"
  "${MOON_JTAC_CODE_VERSION}\n")
message(STATUS "moon_jtac_controller code version: ${MOON_JTAC_CODE_VERSION}")
