#include "tt/rider_fall.h"

#include <stdexcept>

namespace tt::fall {
using namespace posture;
namespace ee = gt3r::ee;
namespace {
V3 limit(V3 value,F cap) {
    const auto length_sq=dot(value,value);
    if (cap>f(0) && cap*cap<length_sq)
        return (value*ee::rsqrt(f(1),length_sq))*cap;
    return value;
}
}

// 3C4A80. The collision box and the box used for inertia are different.
Body Body::segment(unsigned index) {
    const auto z=f(0), x05=F::raw(0x3d4ccccc), x075=F::raw(0x3d999999), depth=F::raw(0x3dae147a);
    const auto x10=F::raw(0x3dcccccc),x15=F::raw(0x3e199999),x20=F::raw(0x3e4ccccc);
    const auto x25=f(.25f),x45=F::raw(0x3ee66666);
    Body b;
    b.mass=f(std::array<float,11>{20,15,15,5,5,5,5,8,8,5,5}.at(index));
    V3 radius;
    if (index<3) {
        b.half_size={index==1?x10:x15,index==2?f(.125f):x15,depth};
        b.offset={z,index?x10:x05,-x05};
        radius={F::raw(0x3e333333),x45,f(.125f)};
    } else if(index<7) {
        const auto arm=index<5?x15:x20;
        b.half_size={arm,x05,depth};
        b.offset={index%2?arm:-arm,z,-x05};
        radius={F::raw(0x3e999999),x075,x075};
    } else {
        b.half_size={index<9?x075:x05,index<9?x20:x25,depth};
        b.offset={z,-b.half_size.y,-x05};
        radius={x15,x45,x15};
    }
    const auto moment=[&](F a,F c){return b.mass*(a*a+c*c)/f(3);};
    const auto x=moment(radius.y,radius.z),y=moment(radius.x,radius.z),zz=moment(radius.x,radius.y);
    b.inertia={x,y,zz};
    // The general inverse in 3E8818 divides by the determinant once.
    const auto scale=f(1)/((x*y)*zz);
    b.inverse_inertia.m[0]=(y*zz)*scale;
    b.inverse_inertia.m[4]=(x*zz)*scale;
    b.inverse_inertia.m[8]=(x*y)*scale;
    return b;
}

// 3C4858. Each local frame is attached to a bone, with a separate
// displacement to the centre of mass.
void Body::place(V3 origin,Quat orientation) {
    position=origin+rotate(orientation,offset);
    rotation=orientation;
}

V3 Body::corner(unsigned index) const {
    return {index&1 ? -half_size.x : half_size.x,
            index&2 ? -half_size.y : half_size.y,
            index&4 ? -half_size.z : half_size.z};
}

// 338B38. Signed distance of the deepest corner, zero when outside.
F Body::penetration(V3 normal,F d) const {
    F depth{};
    for (unsigned i=0;i<8;++i) {
        const auto p=rotate(rotation,corner(i))+position;
        const auto signed_distance=dot(normal,p)+d;
        if (signed_distance<depth) depth=signed_distance;
    }
    return depth;
}

V3 Body::point_velocity(V3 local) const {
    const auto inverse=conjugate(rotation);
    return rotate(inverse,velocity)+cross(rotate(inverse,spin),local);
}
V3 Body::point_acceleration(V3 local) const {
    const auto inverse=conjugate(rotation);
    const auto w=rotate(inverse,spin);
    return (rotate(inverse,acceleration)+cross(w,cross(w,local)))+
        cross(rotate(inverse,angular_acceleration),local);
}

// 3C6110. Torque uses the complete force. Only the radial component
// contributes to the force accumulator here.
void Body::apply_joint(V3 local,V3 world_force) {
    const auto arm=rotate(rotation,local);
    torque=torque+cross(arm,world_force);
    const auto length_sq=dot(arm,arm);
    if (F::raw(0x38d1b717)<=length_sq) {
        const auto unit=arm*ee::rsqrt(f(1),length_sq);
        force=force+unit*dot(unit,world_force);
    }
}

namespace {
V3 opposing(V3 v,V3 normal,F speed) {
    const auto t=-(v-normal*speed);
    const auto sq=dot(t,t);
    return sq<F::raw(0x3727c5ac)?V3{}:t*ee::rsqrt(f(1),sq);
}
}

// Both contact helpers take body-local arguments. The first accumulates
// force for supported points. The second immediately changes velocities.
void Body::contact_force(V3 local,V3 normal,F load,F friction,F moment) {
    const auto v=point_velocity(local);
    const auto support=(-normal*dot(normal,point_acceleration(local)))*load;
    const auto tangent=opposing(v,normal,dot(v,normal));
    const auto combined=support+tangent*(ee::sqrt(dot(support,support))*friction);
    force=force+rotate(rotation,combined);
    torque=torque+rotate(rotation,cross(local,combined))*moment;
}

void Body::impact(V3 local,V3 normal,F inverse_mass,F friction,F restitution) {
    const auto inverse=conjugate(rotation);
    const auto v=rotate(inverse,velocity);
    const auto w=rotate(inverse,spin);
    const auto at_point=v+cross(w,local);
    const auto angular=transform(inverse_inertia,cross(local,normal));
    const auto denominator=inverse_mass+dot(normal,cross(angular,local));
    if(ee::abs(denominator)<F::raw(0x3727c5ac)) return;
    const auto speed=dot(at_point,normal);
    const auto impulse=-(speed*(restitution+f(1)))/denominator;
    const auto combined=normal*impulse+opposing(at_point,normal,speed)*(friction*impulse);
    velocity=rotate(rotation,v+combined*inverse_mass);
    spin=rotate(rotation,w+transform(inverse_inertia,cross(local,combined)));
}

// 3C5B68. The stored inverse tensor is in the segment's local axes.
void Body::resolve() {
    acceleration=acceleration+force*(f(1)/mass);
    const auto local=rotate(conjugate(rotation),torque);
    angular_acceleration=angular_acceleration+rotate(rotation,transform(inverse_inertia,local));
    force=torque={};
}

// 3C5D30. Advance with the new velocities and left-compose the turn.
// The caller clears accelerations after the substep.
void Body::advance(Rate rate) {
    acceleration=acceleration-velocity*rate.drag;
    velocity=limit(velocity+acceleration*rate.step,rate.max_speed);
    position=position+velocity*rate.step;
    angular_acceleration=angular_acceleration-spin*rate.spin_drag;
    spin=limit(spin+angular_acceleration*rate.step,rate.max_spin);
    const auto turn=spin*rate.step;
    const auto angle=ee::sqrt(dot(turn,turn));
    const auto delta=F::raw(0x38d1b717)<angle ? axis_angle(turn*(f(1)/angle),angle) : identity();
    rotation=mul(delta,rotation);
}

// 3C53C0
V3 Head::center(const Body& shoulder) const {
    return rotate(shoulder.rotation,offset)+shoulder.position;
}

} // namespace tt::fall
