// Compare the native floating-point operators with the interpreter
// reference functions on the same operands. Never install an external
// floating-point implementation.
#include "base/ee_float.h"

#include <array>
#include <bit>
#include <cstdio>
#include <string_view>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

int main(int argc,char** argv) {
    const bool conversions=argc==2 && std::string_view(argv[1])=="--conversions";
    if(argc!=1 && !conversions)return 2;
    using gt3r::u32;
    namespace ee = gt3r::ee;
    using ee::F;
    static_assert(std::endian::native == std::endian::little);
#ifdef _WIN32
    _setmode(_fileno(stdin), _O_BINARY);
    _setmode(_fileno(stdout), _O_BINARY);
#endif
    std::array<u32, 3> row;
    size_t count = 0;
    while (const auto bytes = std::fread(row.data(), 1, sizeof(row), stdin)) {
        if (bytes != sizeof(row)) {
            std::fprintf(stderr, "Incomplete operand triple at row %zu\n", count);
            return 2;
        }
        const auto [x, y, z] = row;
        if(conversions) {
            // Test the arithmetic used by the port against the guest
            // interpreter's scalar and fixed-point conversions.
            const auto i=std::bit_cast<gt3r::s32>(x);
            const F a=F::raw(x),f=ee::int_to_f(i);
            std::array<u32,10> native{u32(ee::to_int(a)),f.bits};
            std::array<u32,10> scalar{u32(ee::to_int(x)),ee::from_int(i)};
            constexpr std::array<unsigned,4> fraction{0,4,12,15};
            for(size_t p=0;p<fraction.size();++p) {
                const auto n=fraction[p];
                native[2+p]=(f*F::raw((127u-n)<<23)).bits;
                native[6+p]=u32(ee::to_int(a*F::raw((127u+n)<<23)));
                scalar[2+p]=ee::from_fixed(i,n);
                scalar[6+p]=u32(ee::to_fixed(x,n));
            }
            if(native!=scalar) {
                for(size_t op=0;op<native.size();++op)if(native[op]!=scalar[op])
                    std::fprintf(stderr,"Row %zu conversion %zu (%08x) native %08x reference %08x\n",
                                 count,op,x,native[op],scalar[op]);
                return 1;
            }
            if(std::fwrite(native.data(),sizeof(u32),native.size(),stdout)!=native.size())return 2;
            ++count;
            continue;
        }
        const F a = F::raw(x), b = F::raw(y), acc = F::raw(z) * F(1.f);
        const std::array<u32, 8> native = {
            (a + b).bits, (a - b).bits, (a * b).bits, (a / b).bits,
            ee::sqrt(b).bits, ee::rsqrt(a, b).bits, ee::madd(acc, a, b).bits, ee::msub(acc, a, b).bits};
        const auto c = ee::mul(z, 0x3f800000);
        const std::array<u32, 8> scalar = {
            ee::add(x, y), ee::sub(x, y), ee::mul(x, y), ee::div(x, y),
            ee::sqrt(y), ee::rsqrt(x, y), ee::madd(c, x, y), ee::msub(c, x, y)};
        if (native != scalar) {
            for (size_t i = 0; i < native.size(); ++i) {
                if (native[i] != scalar[i])
                    std::fprintf(stderr, "Row %zu op %zu (%08x %08x %08x) native %08x reference %08x\n",
                                 count, i, x, y, z, native[i], scalar[i]);
            }
            return 1;
        }
        if (std::fwrite(native.data(), 1, sizeof(native), stdout) != sizeof(native)) return 2;
        ++count;
    }
    return !count || std::ferror(stdin) || std::fflush(stdout) ? 2 : 0;
}
