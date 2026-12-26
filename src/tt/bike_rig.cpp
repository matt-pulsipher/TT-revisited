#include "tt/bike_rig.h"

#include "gt4r/formats/model/car_model.h"

#include <cmath>

namespace tt {
using namespace gt4r;
namespace {
constexpr size_t kRigBytes = 0xe4;

posture::V3 to_solver(Vec3 v) {
    return {posture::f(v.x), posture::f(v.y), posture::f(v.z)};
}
} // namespace

ByteSpan BikeRig::block(ByteSpan car) {
    if (!car::CarFile::is_car(car)) throw FormatError("Expected CAR4");
    const size_t info = rd32(car, 0x10), end = rd32(car, 0x14);
    if (info < 0x40 || end > car.size() || info > end || end - info < 0x64)
        throw FormatError("Invalid CAR4 info section");
    const size_t at = rd32(car, info + 0x60);
    if (at < info + 0x64 || at > end || end - at < kRigBytes)
        throw FormatError("Missing or truncated bike rig");
    return car.subspan(at, kRigBytes);
}

BikeRig BikeRig::from_car(ByteSpan car) {
    auto rig=parse(block(car));
    rig.category=car[rd32(car,0x10)+2];
    return rig;
}

BikeRig BikeRig::parse(ByteSpan data) {
    const auto scalar = [&](size_t at) {
        const float x = gt3r::read_le<float>(data, at);
        if (!std::isfinite(x)) throw FormatError("Non-finite bike rig value");
        return x;
    };
    const auto point = [&](size_t at) { return Vec3{scalar(at), scalar(at + 4), scalar(at + 8)}; };
    BikeRig b{};
    b.bars=grips::Geometry::parse(data);
    b.head = {0, scalar(0x08), scalar(0x0c)};
    const auto shaft = b.head - point(0x10);
    if (!(length(shaft) > 1e-5f) || !std::isfinite(length(shaft)))
        throw FormatError("Invalid steering axis");
    b.steering_axis = normalize(shaft);
    const Vec3 forward = cross(b.steering_axis, Vec3{1, 0, 0});
    b.fork_offset = scalar(0x1c);
    b.fork_length = scalar(0x20);
    b.fork_min = -scalar(0x28);
    b.fork_max = -scalar(0x24);
    b.arm_min = scalar(0x40);
    b.arm_max = scalar(0x44);
    b.front_axle = b.head - b.steering_axis * b.fork_length + forward * b.fork_offset;
    b.rear_axle = point(0x34);
    b.steer_min = scalar(0x2c);
    b.steer_max = scalar(0x30);
    if (b.steer_min > b.steer_max) throw FormatError("Invalid steering range");
    b.front_radius = scalar(0x4c);
    b.rear_radius = scalar(0x58);
    if (b.front_radius <= 0 || b.rear_radius <= 0 || b.front_axle.z >= b.rear_axle.z)
        throw FormatError("Invalid bike wheel geometry");
    for (size_t i = 0; i < 3; ++i) b.seats[i] = point(0x78 + 12 * i);
    for (size_t i = 0; i < 2; ++i) {
        const size_t at = 0x9c + 24 * (1 - i);
        b.local_grips[i] = point(at);
        b.local_axes[i] = point(at + 12);
        b.pegs[i] = point(0xcc + 12 * (1 - i));
        if (std::abs(length(b.local_axes[i]) - 1) > 0.001f) throw FormatError("Invalid grip axis");
    }
    return b;
}

bool BikeRig::matches_chassis(ByteSpan block, ByteSpan chassis) {
    // The row stores the same float words in a different order and omits
    // the rim radii and two zero X coordinates. Compare without rounding.
    constexpr size_t offsets[] = {0x00, 0x04, 0x38, 0x3c, 0x08, 0x0c, 0x14, 0x18, 0x1c, 0x20,
                                  0x24, 0x28, 0x2c, 0x30, 0x40, 0x44, 0x4c, 0x50, 0x58, 0x5c};
    if (chassis.size() != 117 || block.size() < kRigBytes) return false;
    for (size_t i = 0; i < std::size(offsets); ++i)
        if (rd32(block, offsets[i]) != rd32(chassis, 4 * i)) return false;
    return true;
}

posture::Cockpit BikeRig::cockpit(size_t seat, float steering_radians) const {
    posture::Cockpit c;
    c.handlebars = true;
    c.seat = to_solver(seats.at(seat));
    c.wheel = to_solver(head);
    c.column = to_solver(steering_axis);
    const auto turn = posture::axis_angle(c.column, posture::f(steering_radians));
    for (size_t i = 0; i < 2; ++i) {
        c.grip[i] = c.wheel + posture::rotate(turn, to_solver(local_grips[i]));
        c.grip_axis[i] = posture::rotate(turn, to_solver(local_axes[i]));
        c.pedal[i] = to_solver(pegs[i]);
    }
    return c;
}

} // namespace tt
