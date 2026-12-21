# The warnings of `make esp32` (mk/esp32.mk) as far as ESP-IDF allows. The SDK already passes -Wall -Werror -Wextra and
# the options of the chip (-mlongcalls, -ffunction-sections, -fdata-sections, -fno-jump-tables,
# -fno-tree-switch-conversion, -fstrict-volatile-bitfields; -Os is CONFIG_COMPILER_OPTIMIZATION_SIZE).
# The libraries get the rest of the PC build's set, with C11 and -pedantic; their sources include no header of the SDK.
function(brody_warnings target)
    target_compile_options(${target} PRIVATE
        -std=c11 -pedantic -Wshadow -Wdouble-promotion -Wfloat-conversion)
endfunction()
# Code that includes the SDK's headers (main): they are not C11-pedantic clean, so the same without those two options.
function(brody_warnings_sdk target)
    target_compile_options(${target} PRIVATE -Wshadow -Wdouble-promotion -Wfloat-conversion)
endfunction()
# The sources of the tests include stdio.h, which is the SDK's (and not -pedantic clean): C11 and the same warnings.
function(brody_warnings_sources)
    set_source_files_properties(${ARGN} PROPERTIES COMPILE_OPTIONS
        "-std=c11;-Wshadow;-Wdouble-promotion;-Wfloat-conversion")
endfunction()
