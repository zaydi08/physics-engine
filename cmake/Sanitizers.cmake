# AddressSanitizer + UndefinedBehaviorSanitizer.
# Catches out-of-bounds access, use-after-free, signed overflow, misaligned loads, etc.
# at the moment they happen. Keep this on for day-to-day debug builds.
if(PHYS_ENABLE_SANITIZERS)
    if(MSVC)
        add_compile_options(/fsanitize=address)
    else()
        add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
        add_link_options(-fsanitize=address,undefined)
    endif()
endif()
