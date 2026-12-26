#include "tt/bike_joints.h"

#include "tt/bike_sample.h"
#include "tt/bike_tire.h"
#include "base/ee_math.h"

namespace tt::motion {
namespace {
namespace ee=gt3r::ee;
using Matrix=BikeJoints::Matrix;
using Point=BikeJoints::Point;
constexpr F degrees=F::raw(0x42652ee0),joint_degrees=F::raw(0x42652ee1);

F local_y(const Matrix& m,Point v) {
    // 4757FC inverts a rigid matrix first, then 475850 applies it.
    const Point y=m.c[1],t=m.c[3];
    const F origin=ee::madd(ee::madd(y.x*(-t.x),y.y,-t.y),y.z,-t.z);
    return ee::madd(ee::madd(ee::madd(y.x*v.x,y.y,v.y),y.z,v.z),origin,F(1.f));
}

// 475440 includes a final multiply by one when the VU transfers
// the three temporary columns back into the matrix registers.
Matrix compose(const Matrix& base,const Matrix& local) {
    Matrix m;
    for(u32 i=0;i<3;++i) {
        const auto& v=local.c[i];
        auto lane=[&](F Point::*k) {
            F x=ee::madd(base.c[0].*k*v.x,base.c[1].*k,v.y);
            x=ee::madd(x,base.c[2].*k,v.z);
            return ee::madd(x,base.c[3].*k,F{})*F(1.f);
        };
        m.c[i]={lane(&Point::x),lane(&Point::y),lane(&Point::z)};
    }
    const auto& t=local.c[3];
    m.c[3]=base.point(t.x,t.y,t.z);
    return m;
}
} // namespace

gt3r::render::Mat4 render_matrix(const Matrix& m) {
    gt3r::render::Mat4 out;
    for(int i=0;i<4;++i) {
        out.at(0,i)=m.c[i].x.host();
        out.at(1,i)=m.c[i].y.host();
        out.at(2,i)=m.c[i].z.host();
    }
    return out;
}

BikeJoints::Parts BikeJoints::parts(const BikeRig& rig) const {
    // 41D850 handles joints 20..22. 21 sits under 20 in the model.
    // 41D700 handles 48/49 under 21/22. Only the latter translates
    // again, by the undeformed length of the swingarm.
    Parts out{};
    out.bars=compose(Matrix::identity(),bars);
    out.slider=compose(out.bars,slider);
    out.arm=compose(Matrix::identity(),arm);
    out.front=out.slider;
    out.front.rotate_x(wheels[0].angles.x);
    out.rear=out.arm;
    const F x(rig.rear_axle.x),y(rig.rear_axle.y),z(rig.rear_axle.z);
    out.rear.translate({},{},ee::sqrt((x*x+y*y)+z*z));
    out.rear.rotate_x(wheels[1].angles.x);
    return out;
}

static void articulate(BikeJoints& out,const BikeRig& rig,F rake,F rest);

BikeJoints bike_joints(const BikeRig& rig,const Input& bike,F offset) {
    const auto p=bike.params;
    const BikeSample sample{bike.state};
    const auto blend=[&](u32 now,u32 prev) {return sample.interpolate(now,prev,offset);};
    const auto& g=rig.bars;
    const F rake=ee::atan((g.lower_z-g.head.z)/(g.lower_y-g.head.y));
    const F rest=-ee::atan(F(rig.rear_axle.y)/F(rig.rear_axle.z));
    BikeJoints out{};
    // 37B570 and 37B640 sample the same history pair as the camera.
    out.body=Matrix::identity();
    out.body.translate(sample.position(0,offset),sample.position(4,offset),sample.position(8,offset));
    out.body.rotate_y(blend(0x590,0x82c)*degrees);
    out.body.rotate_x(blend(0x588,0x824)*degrees);
    out.body.rotate_z(-(blend(0x58c,0x828)*degrees));

    // 37B830 / 37B760 map callback slots 0 and 2 to the two wheels.
    // 2E6A90 applies the motion ratio around the reference hub height.
    for(u32 i=0;i<2;++i) {
        const u32 w=wheel_offset(i),k=4*i,axle=0x314+0x74*i;
        const F shock=blend(w+0x94,0x838+k);
        const F pivot=p(axle+0x58);
        const F height=((p(axle+12)-shock-p(0x54))-pivot)*p(axle+0x54)+pivot;
        const F steer=i?blend(w,0x848+k):blend(0x680,0x8fc);
        out.wheels[i].position={blend(w+8,0x868+k),height,(i?p(0x14):-p(0x10))-p(0x50)};
        out.wheels[i].angles={-(blend(w+0x24,0x878+k)*degrees)-(i?rest:rake)*joint_degrees,
                              steer*degrees,blend(w+4,0x858+k)*degrees};
    }
    articulate(out,rig,rake,rest);
    return out;
}

// 424FF0. The showroom constructs a front hub from the uncompressed
// geometry. Commands are passed through the sponsor in degrees.
BikeJoints showroom_joints(const BikeRig& rig,F steer) {
    BikeJoints out{};
    out.body=Matrix::identity();
    const auto& g=rig.bars;
    const F rake=ee::atan((g.lower_z-g.head.z)/(g.lower_y-g.head.y));
    const F rest=-ee::atan(F(rig.rear_axle.y)/F(rig.rear_axle.z));
    const F a=F(rig.fork_offset),b=F(rig.fork_length),c=ee::cos(rake),s=ee::sin(rake);
    out.wheels[0].position={g.head.x,g.head.y+a*s-b*c,g.head.z-a*c-b*s};
    out.wheels[1].position={F(rig.rear_axle.x),F(rig.rear_axle.y),F(rig.rear_axle.z)};
    const F command=(steer*F(180.f))/F::raw(0x40490fda);
    out.wheels[0].angles={-(rake*joint_degrees),(command*F::raw(0x3c8efa35))*degrees,{}};
    out.wheels[1].angles={-(rest*joint_degrees),{},{}};
    articulate(out,rig,rake,rest);
    return out;
}

static void articulate(BikeJoints& out,const BikeRig& rig,F rake,F rest) {
    const auto& g=rig.bars;
    // 41B428, 41B548. Steering is clamped after the degree round trip.
    const auto& front=out.wheels[0];
    F yaw=front.angles.y;
    if(F(180.f)<yaw)yaw-=F(360.f);
    yaw=ee::min(ee::max(yaw*F::raw(0x3c8efa34),g.steer_min),g.steer_max);
    out.bars=Matrix::identity();
    out.bars.translate(g.head.x,g.head.y,g.head.z);
    out.bars.rotate_x(rake*joint_degrees);
    out.bars.rotate_y((yaw*F(180.f))/F::raw(0x40490fda));
    const F low(rig.fork_min),high(rig.fork_max),length(rig.fork_length);
    const F slide=ee::min(high,ee::max(low,local_y(out.bars,front.position)+length));
    out.slider=Matrix::identity();
    out.slider.translate({},slide-length,-F(rig.fork_offset));
    out.fork_travel=(slide-high)/(low-high);

    const auto& rear=out.wheels[1].position;
    const F down(rig.arm_min),up(rig.arm_max);
    const F angle=ee::min(up,ee::max(down,-ee::atan(rear.y/rear.z)-rest));
    out.arm=Matrix::identity();
    out.arm.rotate_x((angle+rest)*joint_degrees);
    out.arm_travel=(angle-down)/(up-down);
}
} // namespace tt::motion

