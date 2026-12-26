#pragma once

#include "gt4r/base/program_random.h"
#include "base/ee_math.h"
#include <charconv>
#include <chrono>
#include <cstdlib>
#include <optional>
#include <string_view>

namespace tt::menu_draw {
using gt4r::u32;
using gt4r::s32;

// For a repeatable input trace the runner can supply the hardware
// counter. The generator still advances once for every timed draw.
inline u32 timer() {
    static const auto fixed=[]() -> std::optional<u32> {
        if(const char* value=std::getenv("TTR_MENU_COUNTER")) {
            const auto end=value+std::string_view(value).size();
            u32 ticks=0;
            auto [p,error]=std::from_chars(value,end,ticks);
            if(error==std::errc{} && p==end)return ticks;
        }
        return {};
    }();
    if(fixed)return *fixed;
    using namespace std::chrono;
    return u32(duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count());
}

// 26E12C and 26E2B8 both call 4B2B08. Add the counter to the draw
// before forming the float. Only the generator state advances.
inline s32 timed(gt4r::ProgramRandom& random,u32 ticks,s32 lo,s32 hi) {
    using namespace gt3r::ee;
    const auto bits=gt4r::ProgramRandom::float_bits(random.step()+ticks);
    return to_int(F::raw(bits)*int_to_f(s32(u32(hi)-u32(lo)))+int_to_f(lo));
}
} // namespace tt::menu_draw

