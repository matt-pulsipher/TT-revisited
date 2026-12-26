#include "tt/bike_engine.h"
#include "tt/bike_parameters.h"
#include "tt/bike_rig.h"
#include "base/ee_math.h"
#include "gt4r/sim/ai/ee_math.h"
#include "gt4r/sim/convert.h"

#include <algorithm>
#include <cmath>

namespace tt {
using namespace gt4r;
using gt3r::ee::F;
using gt3r::ee::int_to_f;
using gt3r::ee::to_int;
using sim::Spec;

F BikeParameters::f(u32 at) const {
    if (at > size - 4 || !written[at] || !written[at+1] || !written[at+2] || !written[at+3])
        throw FormatError("Unmodeled bike parameter");
    return F::raw(rd32(bytes, at));
}

u16 BikeParameters::h(u32 at) const {
    if (at > size - 2 || !written[at] || !written[at+1]) throw FormatError("Unmodeled bike parameter");
    return rd16(bytes, at);
}

void BikeParameters::put_byte(u32 at, int value) {
    bytes.at(at) = u8(value);
    written.set(at);
}

void BikeParameters::put_half(u32 at, int value) {
    put_byte(at, u8(value));
    put_byte(at + 1, u16(value) >> 8);
}

void BikeParameters::put(u32 at, F value) {
    put_half(at, u16(value.bits));
    put_half(at + 2, value.bits >> 16);
}

void BikeParameters::table(u32 at, int count, u32 x, u32 y) {
    if (at % 4 || at > size-12 || count < 1 || u32(count) > size/4 ||
        x > size-4*count || y > size-4*count) throw FormatError("Invalid bike parameter table");
    put_half(at, count);
    put_half(at+2, 0);
    for (u32 pos : {at+4, at+8}) {
        const u32 target = pos == at+4 ? x : y;
        put_half(pos, target);
        put_half(pos+2, 0);
        pointers.set(pos/4);
    }
}

std::array<u8, BikeParameters::size> BikeParameters::relocated(u32 base) const {
    if (base > 0xffffffffu-size) throw FormatError("Invalid bike record base");
    auto result = bytes;
    for (u32 i = 0; i < size; i += 4) if (pointers[i/4]) {
        const u32 address = base + rd32(bytes, i);
        for (int k = 0; k < 4; ++k) result[i+k] = u8(address >> (8*k));
    }
    return result;
}

namespace {
constexpr auto one = F::raw(0x3f800000), half = F::raw(0x3f000000);
constexpr auto milli = F::raw(0x3a83126e), centi = F::raw(0x3c23d70a), tenth = F::raw(0x3dcccccc);
constexpr auto rpm_to_rad = F::raw(0x3dd6774e), circle = F::raw(0x40c90fda), gravity = F::raw(0x411ccccc);

F body(BikeParameters& p, const Spec& s, ByteSpan rig) {
    const auto d = [rig](u32 at) { return F::raw(rd32(rig, at)); };
    // 2FE6E8, 2FEA08. The angle and the two separate trig calls matter.
    const F rake = sim::ai::atan2(-(d(0x18) - d(0x0c)), -(d(0x14) - d(8)));
    const F c = gt3r::ee::cos(rake), sn = gt3r::ee::sin(rake);
    const F front_z = (d(0x0c) - d(0x1c) * c) - d(0x20) * sn;
    const F front_y = (d(8) + d(0x1c) * sn) - d(0x20) * c;
    const F base = d(0x3c) - front_z;
    // 308B24..78. Apply the percentage before either occupant. The
    // halfword at 1094 and the floating mass are independent.
    const int weight=s.weight_kg(),pct=s.b(8);
    const bool scale=pct && pct!=100;
    p.put_half(0x1094,(scale?weight*pct/100:weight)+s.b(5));
    F mass=int_to_f(weight);
    if(scale)mass*=int_to_f(pct)/int_to_f(100);
    F share=int_to_f(s.b(0x22))*centi;
    F inertia{},vertical_inertia{},rise{};
    if(s.b(5)) {
        // 308C10..8CE0. Shift the axle split and height with the extra
        // load. Each parallel-axis term has two separate multiplies.
        const F load=int_to_f(s.b(5));
        const F position=int_to_f(50-s.sb(6))*centi;
        const F total=mass+load;
        const F before=share;
        share=(mass*before+load*position)/total;
        const F bike_arm=base*(before-share), load_arm=base*(share-position);
        inertia=(mass*bike_arm)*bike_arm+(load*load_arm)*load_arm;
        const F height=int_to_f(s.sb(9))*centi;
        rise=(height*load)/total;
        const F offset=height-rise;
        vertical_inertia=(mass*rise)*rise+(load*offset)*offset;
        mass=total;
    }
    const F center = -(d(0x3c) * (one - share) + front_z * share);
    if (!(base > F{}) || !(c > F{})) throw FormatError("Invalid bike axis");
    p.put(0, int_to_f(s.sh(0x12)) * milli - center);
    p.put(4, int_to_f(s.sh(0x14)) * milli + center);
    p.put(8, int_to_f(s.sh(0x16)) * milli);
    p.put(0xc, int_to_f(s.sh(0x18)) * milli);
    p.put(0x10, base - base * share);
    p.put(0x14, base * share);
    p.put(0x18, base);
    p.put(0x20, one - share);
    p.put(0x24, share);
    p.put_byte(0x30, 1);
    // 308E40 adds the rider after the balance calculation.
    p.put(0x48,mass+int_to_f(70));
    p.put(0x50, center);
    p.put(0x58, -d(0x2c));
    for (u32 a = 0; a < 2; ++a) {
        const F radius = d(0x4c + 12*a) - int_to_f(20) * F::raw(0x38d1b715);
        if (!(radius > F{})) throw FormatError("Invalid bike wheel radius");
        p.put(0x2d0 + 4*a, radius);
        p.put(0x2d8 + 4*a, one / radius);
        p.put(0x2e0 + 4*a, d(0x50 + 12*a));
        p.put(0x2e8 + 4*a, radius - d(0x48 + 12*a));
    }
    p.put(0x1048, rake);
    p.put(0x104c, c);
    p.put(0x1050, sn);
    p.put(0x368, one / (c*c));
    p.put(0x36c, front_y);
    p.put(0x3dc, one);
    p.put(0x3e0, d(0x38));
    p.put(0x1134, p.f(0x2d0) * gt3r::ee::tan(rake) - d(0x1c) / c);

    const F yaw = int_to_f(s.b(0x24) * 10), pitch = int_to_f(s.b(0x25) * 10);
    const F roll = int_to_f(s.b(0x26) * 10);
    if (yaw == F{} || pitch == F{} || roll == F{}) throw FormatError("Invalid bike inertia");
    // 309C88..9DDC. Only the stored moments get the increments.
    // The reciprocals and axle factors still use the base values.
    p.put(0x118, yaw + inertia);
    p.put(0x11c, pitch + inertia);
    p.put(0x120, roll + vertical_inertia);
    p.put(0x124, one / yaw);
    for (u32 a = 0; a < 2; ++a) {
        const F arm = p.f(0x10 + 4*a);
        p.put(0x128 + 4*a, arm / pitch);
        p.put(0x130 + 4*a, half / roll);
        p.put(0x138 + 4*a, (int_to_f(25) * centi) / (pitch + (p.f(0x48) * arm) * arm));
    }
    return rise;
}

void clearance(BikeParameters& p, ByteSpan car) {
    const u32 info = rd32(car, 0x10), end = rd32(car, 0x14);
    const u32 start = rd32(car, info + 0x34), n = rd32(car, info + 0x30);
    if (start > end || (n && start < info + 0x64) || n > (end - start) / 16)
        throw FormatError("Invalid CAR4 lean clearance points");
    const F r = p.f(0x2e4) * half;
    F limit = int_to_f(46) * F::raw(0x3c8efa34);
    const F margin = int_to_f(45) * F::raw(0x3ae4c385);
    for (u32 i = 0; i < n; ++i) {
        const u32 at = start + 16*i;
        const F x = F::raw(rd32(car, at) & 0x7fffffff), y = F::raw(rd32(car, at + 4));
        if (x < r) continue;
        const F h = ((p.f(0x3c) + p.f(0x54)) + y) - r;
        F angle = F::raw(0x3fc90fda);
        for (int k = 0; k < 3; ++k) angle = sim::ai::atan2(h, x - r / gt3r::ee::sin(angle));
        limit = std::min(limit, angle - margin);
    }
    p.put(0x113c, limit);
    p.put(0x1138, gt3r::ee::tan(limit));
}

void engine(BikeParameters& p, const Spec& s) {
    const auto block = bike_engine(s);
    p.table(0x140, block.torque.n, 0x14c, 0x1ac);
    p.put_half(0x20c, block.rev_limit);
    p.put_half(0x20e, block.idle);
    for (int i = 0; i < block.torque.n; ++i) {
        p.put(0x14c + 4*i, block.torque.x[i]);
        p.put(0x1ac + 4*i, block.torque.y[i]);
    }
    p.put(0x210, block.friction);
}

F curve(const BikeParameters& p, F omega) {
    const int n = p.h(0x140);
    if (omega <= p.f(0x14c)) return p.f(0x1ac);
    for (int i = 1; i < n; ++i) {
        const F right = p.f(0x14c + 4*i);
        if (omega > right) continue;
        const F left = p.f(0x148 + 4*i), a = p.f(0x1a8 + 4*i), b = p.f(0x1ac + 4*i);
        return omega == right ? b : a + (b - a) * (omega - left) / (right - left);
    }
    return p.f(0x1a8 + 4*n);
}

// Fresh engine, 100 rpm grid, first equal maximum wins.
struct Peaks { int rpm; F torque, power; };
Peaks engine_peaks(const BikeParameters& p, const Spec& s) {
    int best_rpm = 0;
    F power, torque;
    for (int rpm = s.b(0xc0) * 100; rpm <= p.h(0x20c); rpm += 100) {
        const F omega = int_to_f(rpm) * rpm_to_rad;
        const F t = curve(p, omega) / gravity;
        torque = std::max(torque, t);
        const F ps = t * int_to_f(rpm) / F::raw(0x44330ccc);
        if (power < ps) {
            power = ps;
            best_rpm = rpm;
        }
    }
    return {best_rpm, torque, power};
}

void transmission(BikeParameters& p, const Spec& s, const Peaks& peaks) {
    const auto d=bike_gears(s,p.h(0x20e),p.f(0x2d4));
    const int n=d.gears, kind=d.kind;
    const F final = int_to_f(s.sh(0x150) < 500 ? 4000 : s.sh(0x150)) * milli;
    p.put_byte(0x240, d.layout);
    p.put_byte(0x242, n);
    p.put_byte(0x243, d.driven_axle);
    p.put_byte(0x251, 1);
    p.put_byte(0x252, kind);
    for (int i = 0; i <= n; ++i) {
        p.put(0x280 + 4*i, d.ratio[i]);
        p.put(0x2a8 + 4*i, d.gear_speed[i]);
    }
    p.put(0x24c, int_to_f(s.h(0xb8)) * milli);
    p.put(0x308, one / p.f(0x24c));
    for (u32 a = 0; a < 2; ++a) {
        const F wheel = int_to_f(s.sh(0x174 + 2*a)) * centi;
        const F shaft = int_to_f(s.sh(0x164 + 2*a)) * centi;
        const F inv = p.f(0x2d8 + 4*a);
        p.put(0x2f4 + 4*a, p.f(0x2d0 + 4*a) / wheel);
        p.put(0x2fc + 4*a, shaft * final + (wheel + wheel));
        p.put(0x30c + 4*a, (wheel * inv) * inv);
    }
    p.put(0x304, one / (p.f(0x2fc) + p.f(0x300)));
    const int up=d.up_rpm;
    p.put_half(0x26c, d.launch_rpm);
    p.put_half(0x26e, up);
    p.put_byte(0x253, up < 4500 ? 1 : up < 5000 ? 2 : 3);
    for (int i = 1; i < n; ++i) p.put_half(0x26e + 2*i,d.down_rpm[i-1]);
    const F top = (int_to_f(p.h(0x20c)) * rpm_to_rad) / p.f(0x2a8 + 4*n);
    p.put(0x101c, std::min(F::raw(0x43a6aaaa), top));
    if (kind == 7) {
        p.put(0x288, p.f(0x288) / p.f(0x284));
        p.put_half(0x270, std::min(up - 500, peaks.rpm));
        p.put(0x29c, int_to_f(20) * tenth);
        p.put(0x2a0, int_to_f(50) * centi);
        p.put(0x2a4, one / peaks.torque);
        p.put(0x2c4, int_to_f(12) * centi);
        p.put(0x2c8, (int_to_f(60) * tenth) / (one - p.f(0x288)));
        p.put(0x2cc, (int_to_f(s.b(0x159)) * tenth) / (int_to_f(up) * rpm_to_rad));
    }
}

void steering(BikeParameters& p, const Spec& s) {
    constexpr u32 order[] = {0, 2, 1};
    for (u32 k = 0; k < 3; ++k) {
        const u32 at = 0x5c + k*0x3c, x = at + 12, y = at + 36;
        const u32 row = 0x184 + 12*order[k], n = s.b(0x180 + order[k]);
        if (n != 6) throw FormatError("Invalid stock steering table");
        p.table(at, n, x, y);
        for (u32 i = 0; i < n; ++i) {
            p.put(x + 4*i, int_to_f(s.b(row+i)) * F::raw(0x3e8e38e3));
            p.put(y + 4*i, (int_to_f(s.b(row+6+i)) * F::raw(0x3e4ccccc)) * F::raw(0x3c8efa34));
        }
    }
    const F factor = sim::ai::atan2(p.f(0x18), p.f(0x18)) / F::raw(0x3f490fd9);
    p.put(0x110, factor);
    p.put(0x114, factor);
}

void tires(BikeParameters& p, const Spec& s) {
    // The four TT curve builders match GT4. Move the six records and
    // surface maps together, then apply TT's own static load and floor.
    constexpr u32 shift = 0x44, stride = 0x1ec;
    for (u32 i = 0; i < 6; ++i) {
        const u32 b = Spec::tire_block(i);
        if (!s.b(b+8) || s.b(b+8) > 8 || !s.b(b+9) || !s.b(b+10) ||
            s.b(b+9) > 8 || s.b(b+10) > 8 || s.b(b+9) + s.b(b+10) > 13 ||
            !s.b(b+11) || s.b(b+11) > 4 || !s.b(b+12) || s.b(b+12) > 6)
            throw FormatError("Invalid TT tire curves");
    }
    sim::ParamBlock temp;
    temp.base = shift;
    sim::convert_tire_records(s, sim::Program{}, temp, 3);
    for (u32 i = 0x454; i < 0x100c; ++i) p.put_byte(i, temp.b(i - shift));
    for (u32 i = 0; i < 6; ++i) {
        const u32 r = 0x454 + stride*i, a = i/3;
        for (u32 t : {0x6cu, 0xbcu, 0xf8u, 0x170u, 0x1acu}) {
            if (!p.h(r + t)) throw FormatError("Expected six active TT tire records");
            p.pointers.set((r + t + 4)/4);
            p.pointers.set((r + t + 8)/4);
        }
        const int percent = s.b(Spec::tire_block(s.b(0x1e0) ? i : i%3));
        const F grip = int_to_f(percent ? percent : 100) * centi;
        p.put(r + 0x68, std::min(one, (int_to_f(80) * centi) / grip));
        const F load = p.f(0x108c+4*a) * half + p.f(0x358+0x74*a);
        const F x = load / p.f(0x2e0+4*a);
        const u32 last = p.h(r + 0x1ac) - 1;
        F y = p.f(r + 0x1c8 + 4*last);
        for (u32 k = 1; k <= last; ++k) {
            const u32 off = r + 4*k;
            const F hi = p.f(off + 0x1b8);
            if (x >= hi) continue;
            const F lo = p.f(off + 0x1b4), left = p.f(off + 0x1c4), right = p.f(off + 0x1c8);
            y = left + (x-lo)*(right-left) / (hi-lo);
            break;
        }
        p.put(r, p.f(r) * y);
    }
    p.put_byte(0x1096, p.f(0x45c) == p.f(0xa20) ? 0 : 1);
    for (u32 a = 0; a < 2; ++a) {
        const u32 x = 0x414 + 16*a, y = x + 32, row = 0x1d0 + 4*a;
        if (s.b(0x1ce + a) != 4) throw FormatError("Invalid TT camber curve");
        p.table(0x3fc + 12*a, 4, x, y);
        for (u32 i = 0; i < 4; ++i) {
            const F v = int_to_f(128 - s.b(row+i)) * F::raw(0x3d8efa34);
            p.put(x + 4*(3-i), v * F::raw(0x3d000000));
            p.put(y + 4*(3-i), int_to_f(s.b(row+8+i)) / int_to_f(200));
        }
        const F low = int_to_f(20) * F::raw(0x42c3ffff), high = int_to_f(40) * F::raw(0x42c3ffff);
        p.put(0x10d4 + 4*a, low - (high-low));
        p.put(0x10dc + 4*a, (high-low) / (p.f(0x2e0 + 4*a) * F::raw(0x46191fff)));
        p.axle_base[a] = int_to_f(900 + s.b(0x2a+a)) * milli;
    }
    p.put(0x100c, one / (int_to_f(50) * F::raw(0x3e8e38e3)));
    p.put(0x1010, F::raw(0x3fc90fd9) / (int_to_f(10) * F::raw(0x3e8e38e3)));
}

void brakes(BikeParameters& p, const Spec& s) {
    for (u32 a = 0; a < 2; ++a) {
        const F torque = int_to_f(10 * s.b(0x178 + a)) * gravity;
        p.put(0x105c + 4*a, torque);
        p.put(0x1070 + 4*a, int_to_f(s.b(0x1a8 + a)) * tenth);
        p.put(0x1078 + 4*a, int_to_f(s.b(0x1aa + a)) * centi);
        p.put(0x1080 + 4*a, p.f(0x2d0 + 4*a) / torque);
    }
    p.put(0x1064, int_to_f(10 * s.b(0x17a)) * gravity);
    const F force = p.f(0x105c) * p.f(0x2d8);
    p.put(0x106c, force);
    p.put(0x1068, p.f(0x48) / (force + force));
}

// Paved road, stock setup. The stored speed is the last successful trial
// below the top gear's rev limit, in whole km/h for every stock bike.
void speed_estimate(BikeParameters& p, const Spec& s) {
    constexpr F kph = F::raw(0x3e8e38e3);
    constexpr int speeds[] = {0, 4, 20, 58, 116, 200, 308, 400};
    constexpr int resistance[] = {0, 0, 10, 15, 32, 72, 144, 255};
    auto rolling = [kph, &speeds, &resistance](F v) {
        for (int i = 1; i < 8; ++i) {
            const F hi = int_to_f(speeds[i]) * kph;
            if (v >= hi) continue;
            const F lo = int_to_f(speeds[i-1]) * kph;
            const F a = int_to_f(resistance[i-1]) * milli, b = int_to_f(resistance[i]) * milli;
            return a + ((v - lo) * (b - a)) / (hi - lo);
        }
        return int_to_f(resistance[7]) * milli;
    };
    const F area = int_to_f(s.sh(0x40)) / int_to_f(10000);
    const F pressure = area * ((int_to_f(12) * tenth) * half);
    const F drag = int_to_f(s.b(0x42)) * centi;
    p.put(0x10b0, drag);
    p.put(0x10b4, pressure * drag);
    p.put(0x10b8, pressure * (int_to_f(s.b(0x43)) * centi));
    p.put(0x10bc, pressure * (int_to_f(s.b(0x44)) * centi));
    const int limit = to_int(p.f(0x101c) * F::raw(0x40666666));
    int gear = 1;
    for (int speed = 0; speed < limit; speed += 1 + limit / 500) {
        const F v = int_to_f(speed) * kph, v2 = v*v;
        const F ratio = p.f(0x2a8 + 4*gear);
        F omega = v * ratio, scale = one;
        if (s.b(0x158) == 7) {
            const F hold = int_to_f(p.h(0x270)) * rpm_to_rad;
            if (omega >= hold) {
                scale = std::max(hold / omega, p.f(0x288));
                omega = omega * scale;
            }
        }
        const F thrust = (curve(p, omega) * ratio) * scale;
        const F load = (p.f(0x1088) + p.f(0x10b8) * v2) + p.f(0x10bc) * v2;
        const F drag_force = (rolling(v) * (int_to_f(30) * centi)) * load + p.f(0x10b4) * v2;
        if (thrust > drag_force) p.put(0x101c, v);
        if (s.b(0x158) != 7 && gear < s.gears() && to_int(omega * int_to_f(60) / circle) > p.h(0x26e))
            ++gear;
    }
}

void finish(BikeParameters& p, const Spec& s, const Peaks& peaks) {
    p.put_byte(0x1097, s.b(0x11c));
    p.put(0x1098, int_to_f(s.b(0x112)));
    // 3153F8 supplies the tachometer indices.
    p.put_byte(0x10c0, s.b(0x110) ? s.b(0x110) : p.h(0x26e) / 100);
    p.put_byte(0x10c1, s.b(0x111) ? s.b(0x111) : (p.h(0x20c) + 900) / 1000);
    p.put_byte(0x10c2, s.b(0xa8));
    p.put_byte(0x111e, s.b(3) ? s.b(3) : 1);
    p.put_byte(0x111f, s.b(0x210) >= 150);
    p.put(0x1120, int_to_f(s.b(0x11d)) * centi);
    p.put(0x1124, int_to_f(s.sh(0x11e) * 100));
    // Bike override in 3A03D8, after the car's power calculation.
    p.put(0x1128, s.b(0x120) ? half : one);
    for (u32 a = 0; a < 2; ++a) {
        const F camber = -((int_to_f(s.b(0x88+a)) * tenth) * F::raw(0x3c8efa34));
        p.put(0x1028 + 4*a, camber);
        p.put(0x1030 + 4*a, int_to_f(s.sb(0x90+a)) * F::raw(0x3c8efa34));
        // 2FD3D0 returns the value of the third knot at zero camber.
        if (camber != F{} || p.f(0x41c + 16*a) != F{}) throw FormatError("Expected stock camber");
        p.put(0x1038 + 4*a, p.f(0x43c + 16*a));
        p.put(0x1040 + 4*a, int_to_f(s.b(0x88+a)) * centi);
        const F toe = int_to_f(int(s.b(0x8e + a))-128) * half * milli;
        p.put(0x1054 + 4*a, sim::ai::atan2(toe, p.f(0x2d0+4*a)));
    }
    // Stock human slot on pavement. 30B440 disables the ASM bits for
    // layout 1. Its gains remain in the record. The TCS index survives.
    for (u32 i = 0; i < 6; ++i)
        p.put(0x10e4 + 16*(i/3) + 4*(i%3), int_to_f(s.b(0x1ba+i)) * centi);
    p.put(0x1104, int_to_f(s.b(0x1c2)) * tenth);
    p.put(0x1108, int_to_f(s.b(0x1c0)) * tenth);
    p.put(0x110c, int_to_f(s.b(0x1c1)) * centi);
    const int pct = s.b(0x1c3);
    p.put(0x1110, !pct || pct == 100 ? one : int_to_f(pct) * centi);

    const F share = int_to_f(s.weight_kg()) / int_to_f(100);
    p.put(0x1140, (share * gravity) * F::raw(0x419fffff));
    p.put(0x1144, share / F::raw(0x401fffff));

    // 3A4C70. Stock TT has no motor contribution or active aero.
    const F aero = ((p.f(0x10b8) + p.f(0x10bc)) * half - p.f(0x10b4)) + one;
    const F g = p.f(0x45c), m = p.f(0x48);
    const F numerator = (((g*g) * peaks.power) * peaks.power) * gt3r::ee::sqrt(peaks.torque);
    p.pace_base = (numerator / (m * gt3r::ee::sqrt(m))) * aero;
    p.grid_grip(false, {});
}

void damper(BikeParameters& p, u32 out, const Spec& s, u32 row, F motion, F scale) {
    const auto velocity = [&](u32 i) { return (int_to_f(s.b(row + i)) * centi) * scale; };
    const auto force = [&](u32 i) { return ((int_to_f(s.b(row + i)) * int_to_f(5)) * gravity) * motion; };
    const F v = velocity(0), w = velocity(2), f = force(1), g = force(3);
    const F d = f*w - g*v, e = (f*f)*w - (g*g)*v;
    F offset, intercept, gain;
    if (v != F{} && f != F{} && w > v && g > f && d > F{} && e <= F{}) {
        const F q = e / (d + d), r = ((f*g) * (g-f)) / d;
        gain = gt3r::ee::sqrt(r);
        offset = -(q*q) / r;
        intercept = -gain * gt3r::ee::sqrt(-offset);
    }
    p.put(out, offset);
    p.put(out + 4, intercept);
    p.put(out + 8, gain);
}

void suspension(BikeParameters& p, const Spec& s, ByteSpan rig, F rise) {
    // 3079A0, 307C90. One wheel per axle. Only the front ratio takes rake.
    for (u32 a = 0; a < 2; ++a) {
        const u32 out = 0x314 + a*0x74, row = 0x58 + a*0x18;
        const F ratio = int_to_f(s.b(0x8c + a)), c = a ? one : p.f(0x104c);
        if (ratio == F{} || !s.b(row)) throw FormatError("Invalid spring or motion ratio");
        const F motion = (ratio * centi) / c, scale = (int_to_f(100) / ratio) * c;
        const F rate = int_to_f(s.b(row)) * F::raw(0x4474fffe);
        p.put(out + 0x14, (rate * motion) * motion);
        for (u32 k = 0; k < 2; ++k)
            damper(p, out + 0x18 + 16*k, s, row + 4 + 4*k, motion, scale);
        p.put(out + 0x38, (int_to_f(s.b(row + 1)) * int_to_f(10)) * gravity);
        p.put(out + 0x3c, (int_to_f(s.b(row + 2)) * int_to_f(10000)) * gravity);
        const F unsprung = int_to_f(s.b(row + 3)) * F::raw(0x3e800000);
        p.put(out + 0x40, unsprung);
        p.put(out + 0x44, unsprung * gravity);
        p.put(out + 0x48, (int_to_f(s.b(row + 13)) * int_to_f(10)) * gravity);
    }
    const F mass = p.f(0x48), sprung = mass - (p.f(0x354) + p.f(0x3c8));
    const F reference = p.f(0x2d4) - F::raw(rd32(rig, 0x38));
    const F lift = int_to_f(5 * s.b(0x27)) * milli + rise; // 309F74
    const F height = reference + lift;
    p.put(0x3c, (reference * p.f(0x24) + reference * p.f(0x20)) + lift);
    p.put(0x40, height);
    p.put(0x44, height);
    p.put(0x4c, sprung);
    p.put(0x54, -lift);
    p.put(0x10ac, lift);
    p.put(0x38, (sprung / mass) * (((p.f(0x3c) - p.f(0x2d4)) * half) / p.f(0x18)));
    p.put(0x1088, mass * gravity);
    for (u32 a = 0; a < 2; ++a) {
        const u32 out = 0x314 + a*0x74;
        const F share = p.f(0x24 - 4*a);
        const F load = (sprung * gravity) * share;
        p.put(0x108c + 4*a, load);
        p.put(0x109c + 4*a, int_to_f(s.b(0x38 + a)));
        p.put(0x10a4 + 4*a, one / ((int_to_f(s.sh(0x3a)) * gravity) * share));
        const F k = p.f(out + 0x14);
        const F sag = -load / k;
        const F bound = std::min(height, (reference - p.f(0x54)) - int_to_f(s.b(0x92 + a)) * milli);
        const F gap = int_to_f(s.sh(0x66 + 0x18*a)) * milli;
        const F stop = (sag - height) + bound;
        p.put(out + 0x10, sag);
        p.put(out + 0x0c, (p.f(0x2d0 + 4*a) - height) + sag);
        p.put(out + 4, stop);
        p.put(out, bound + gap > height ? stop : stop + gap);
        p.put(out + 8, std::min(sag + int_to_f(s.b(0x94 + a)) * milli, p.f(out + 0x44) / k));
    }
    const F front = p.f(0x320) - p.f(0x31c), rear = p.f(0x394) - p.f(0x390);
    p.put(0x360, front < rear ? p.f(0x31c) - (rear - front) : p.f(0x31c));
    p.put(0x3d4, rear < front ? p.f(0x390) - (front - rear) : p.f(0x390));
}
} // namespace

// 309274..3092FC tests F+486 == 2. Even the default 100 percent
// executes a multiply, which rounds down on the EE. A human under
// rolling control retains the unadjusted front and rear values.
void BikeParameters::grid_grip(bool opponent, std::array<u8,2> percent) {
    for (u32 a = 0; a < 2; ++a) {
        F value = axle_base[a];
        if (opponent) value *= int_to_f(percent[a] ? percent[a] : 100) * centi;
        put(0x1014 + 4*a, value);
    }
    const F grip = (f(0x1014) + f(0x1018)) * half;
    const F effort = pace_base * grip;
    const F pace = gt3r::ee::sqrt(gt3r::ee::sqrt(gt3r::ee::sqrt(effort))) / F::raw(0x40200000);
    put(0x1024, pace < F{} ? centi : std::min(one, pace));
}

BikeParameters bike_parameters(const sim::Spec& s, ByteSpan car) {
    if (s.b(2) != 1 || s.weight_kg() <= 0 || s.b(0x29))
        throw FormatError("Expected a TT bike and standard fork");
    const auto rig = BikeRig::block(car);
    BikeRig::parse(rig);
    BikeParameters p;
    const F rise=body(p, s, rig);
    steering(p, s);
    engine(p, s);
    const auto peaks = engine_peaks(p, s);
    transmission(p, s, peaks);
    suspension(p, s, rig, rise);
    clearance(p, car);
    tires(p, s);
    brakes(p, s);
    speed_estimate(p, s);
    finish(p, s, peaks);
    return p;
}
} // namespace tt
