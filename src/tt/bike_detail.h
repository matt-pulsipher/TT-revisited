#pragma once

#include "tt/motorcycle.h"
#include "base/ee_float.h"
#include <array>
#include <vector>

namespace tt {
// 2D4220..2D42AC sets two values on each RaceCarModel. The model
// program then selects its branches independently, including the rims.
struct BikeDetail {
    using F=gt3r::ee::F;
    using Vec=gt3r::render::Vec3;
    using Mat=gt3r::render::Mat4;
    enum { FrontRim=Motorcycle::Count, RearRim, Count };
    static constexpr int parent(int i) {
        return i==FrontRim?int(Motorcycle::Front):i==RearRim?int(Motorcycle::Rear):i;
    }
    struct Switch {
        Vec center;
        float size;
        int count;
    };
    struct View {
        Vec eye{},forward{};
        float scale=0,limit=0;
        int forced=0;
    };
    struct Selection {
        std::array<int,Count> level{};
        float size=0;
        size_t triangles=0;
    };
    using Parts=std::array<Motorcycle::Model,Count>;
    std::array<std::vector<Switch>,Count> switches;
    std::array<std::array<size_t,3>,Count> triangles{};
    size_t nearest=0;

    static F scale(F height,F factor);
    static F projected(F scale,F size,F depth);
    static F threshold(F limit,bool followed);
    static int level(F size,F limit,int forced,int count);
    static BikeDetail read(gt3r::ByteSpan file);
    int levels(int part) const;
    int levels() const;
    // Build once. Keep geometry and material decisions out of ride state.
    void append(Parts&,Motorcycle&,int level);
    Selection select(const View&,const Mat& body,const std::array<Mat,Motorcycle::Count>& parts) const;
};
} // namespace tt

