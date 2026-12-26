# The engine's BuildInfo identifies GT4 and GT3. Record the independent
# TT checkout in benchmark reports too, including incremental builds.
set(status_known false)
set(dirty false)
execute_process(COMMAND "${GIT_EXECUTABLE}" rev-parse --verify HEAD
    WORKING_DIRECTORY "${ROOT}" RESULT_VARIABLE result
    OUTPUT_VARIABLE revision OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
if(result EQUAL 0)
    execute_process(COMMAND "${GIT_EXECUTABLE}" --no-optional-locks status --porcelain
        WORKING_DIRECTORY "${ROOT}" RESULT_VARIABLE result
        OUTPUT_VARIABLE changes OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
    if(result EQUAL 0)
        set(status_known true)
        if(changes)
            set(dirty true)
        endif()
    endif()
else()
    set(revision "")
endif()
file(CONFIGURE OUTPUT "${OUT}" CONTENT [=[
#pragma once
namespace tt {
inline constexpr const char* revision = "@revision@";
inline constexpr bool dirty = @dirty@;
inline constexpr bool status_known = @status_known@;
}
]=] @ONLY)
