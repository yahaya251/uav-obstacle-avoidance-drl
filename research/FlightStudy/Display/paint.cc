// Presentation layer only. Marker messages stay in the isolated Gazebo GUI.
// Changing this viewer cannot change a recorded flight or a control input.
#include <gz/transport/Node.hh>
#include <gz/msgs/marker.pb.h>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <array>
#include <sstream>
#include <string>
using Marker=gz::msgs::Marker;
using Colour=std::array<float,3>;
const Colour ppo{0.04,.90,.92},apf{.96,.31,.78},goal{.18,.93,.54},obs{.97,.50,.10},ink{.97,.99,1.},dark{.05,.09,.14};
gz::transport::Node *bus;
void mark(int id,Marker::Type kind,double x,double y,double z,double w,double h,double d,
          Colour rgb,double yaw=0.,double pitch=0.){
    Marker m;
    m.set_ns("WIA_Flight_Replay");
    m.set_action(Marker::ADD_MODIFY); m.set_id(id); m.set_type(kind);
    auto *p=m.mutable_pose()->mutable_position();
    p->set_x(x);p->set_y(y);p->set_z(z);
    auto *q=m.mutable_pose()->mutable_orientation();
    q->set_x(-std::sin(yaw*.5)*std::sin(pitch*.5));
    q->set_y(std::cos(yaw*.5)*std::sin(pitch*.5));
    q->set_z(std::sin(yaw*.5)*std::cos(pitch*.5));
    q->set_w(std::cos(yaw*.5)*std::cos(pitch*.5));
    auto *s=m.mutable_scale();s->set_x(w);s->set_y(h);s->set_z(d);
    auto *mat=m.mutable_material();auto *c=mat->mutable_diffuse();
    c->set_r(rgb[0]);c->set_g(rgb[1]);c->set_b(rgb[2]);c->set_a(1.);
    *mat->mutable_ambient()=*c;
    if(rgb!=obs)*mat->mutable_emissive()=*c;
    if(!bus->Request("/marker",m))std::cerr<<"Missing marker "<<id<<"\n";
}
void caption(){
    int id,w,n;
    double x,y,z,unit;
    std::cin>>id>>x>>y>>z>>w>>unit>>n;
    Marker m;
    m.set_action(Marker::ADD_MODIFY); m.set_id(id);
    m.set_ns("WIA_Flight_Replay"); m.set_type(Marker::TRIANGLE_LIST);
    auto *p=m.mutable_pose()->mutable_position();
    p->set_x(x);p->set_y(y);p->set_z(z);
    m.mutable_pose()->mutable_orientation()->set_w(1.);
    auto *s=m.mutable_scale();s->set_x(1.);s->set_y(1.);s->set_z(1.);
    auto *mat=m.mutable_material();
    auto *c=mat->mutable_diffuse();
    auto colour=id==1?ink:(id==2?apf:ppo);
    c->set_r(colour[0]);c->set_g(colour[1]);c->set_b(colour[2]);c->set_a(1.);
    *mat->mutable_ambient()=*c;
    *mat->mutable_emissive()=*c;
    auto point=[&](int u,int v){
        auto *p=m.add_point();
        p->set_x((u-.5*w)*unit); p->set_y((23-v)*unit*1.12); p->set_z(0.);
    };
    for(int j=0;j<n;j++){
        int a,b,c,d;std::cin>>a>>b>>c>>d;
        point(a,d);point(b,d);point(b,c);
        point(a,d);point(b,c);point(a,c);
    }
    if(!bus->Request("/marker",m))std::cerr<<"Missing caption "<<id<<"\n";
}
struct Vehicle {
    double wheelbase{}, length{}, width{}, height{}, radius{}, rotorZ{}, laserZ{}, housing{}, housingHeight{}, yaw{}, pitch{};
} vehicle;
void model(int id,double x,double y,double z, Colour colour){
    if(vehicle.wheelbase>0.) {
        // Positions are logged relative to rest. The marker is level and
        // points east. It does not represent measured body attitude.
        const double a=vehicle.wheelbase/std::sqrt(8.);
        z+=vehicle.height/2.;
        mark(id,Marker::CYLINDER,x,y,.019,vehicle.length,vehicle.width,.011,dark);
        mark(id+1,Marker::BOX,x,y,z,.226,.146,.134,colour);
        for(int i=0;i<2;++i) {
            const double sign=i?1.:-1.;
            mark(id+2+i,Marker::BOX,x,y,z,vehicle.wheelbase,.022,.022,ink,sign*.78539816);
            mark(id+8+i,Marker::BOX,x,y+sign*(vehicle.width-.009)/2,z+.04,vehicle.length,.009,.04,colour);
            mark(id+10+i,Marker::BOX,x+sign*(vehicle.length-.009)/2,y,z+.04,.009,vehicle.width,.04,colour);
            mark(id+12+i,Marker::BOX,x,y+sign*.109,z-vehicle.height/2+.009,.29,.016,.018,ink);
        }
        for(int j=0;j<4;++j)
            mark(id+4+j,Marker::CYLINDER,x+(j<2?a:-a),y+(j%2?a:-a),z+vehicle.rotorZ,
                 2*vehicle.radius,2*vehicle.radius,.012,colour);
        mark(id+14,Marker::CYLINDER,x,y,z+vehicle.laserZ,vehicle.housing,vehicle.housing,vehicle.housingHeight,
             {1.,.70,.14},vehicle.yaw,vehicle.pitch);
        return;
    }
    // Translation follows the log. Body and rotor symbols are enlarged for legibility.
    mark(id,Marker::CYLINDER,x,y,.019,.58,.58,.011,dark);
    z+=.19;
    mark(id+1,Marker::CYLINDER,x,y,z,.38,.38,.21,colour);
    mark(id+2,Marker::BOX,x,y,z+.03,.79,.08,.06,colour,.78539816);
    mark(id+3,Marker::BOX,x,y,z+.03,.79,.08,.06,colour,-.78539816);
    for(int j=0;j<4;j++)
        mark(id+4+j,Marker::CYLINDER,x+(j<2?.253:-.253),y+(j%2?.253:-.253),z+.07,.298,.298,.055,colour);
    mark(id+8,Marker::CYLINDER,x,y,z+.118,.16,.16,.045,ink);
}
int main(){
    gz::transport::Node node;
    bus=&node;
    std::string op;
    int idx=0;
    while(std::cin>>op){
        if(op=="vehicle"){
            auto &v=vehicle;
            if(!(std::cin>>v.wheelbase>>v.length>>v.width>>v.height>>v.radius>>v.rotorZ>>v.laserZ
                 >>v.housing>>v.housingHeight>>v.yaw>>v.pitch))return 2;
        } else if(op=="reset"){
            Marker m;m.set_ns("WIA_Flight_Replay");m.set_action(Marker::DELETE_ALL);
            node.Request("/marker",m);idx=100;
        } else if(op=="post"){
            double x,y,r;std::cin>>x>>y>>r;
            mark(idx++,Marker::CYLINDER,x,y,1.25,r*2,r*2,2.5,obs);
            mark(idx++,Marker::CYLINDER,x,y,2.507,r*2,r*2,.012,{1.,.72,.26});
        } else if(op=="goal"){
            double x,y;std::cin>>x>>y;
            mark(idx++,Marker::CYLINDER,x,y,.041,.70,.70,.044,goal);
            mark(idx++,Marker::CYLINDER,x,y,.069,.38,.38,.022,{.11,.36,.33});
        } else if(op=="caption"){
            caption();
        } else if(op=="pose"){
            int side,trail;double x,y,z;std::cin>>side>>x>>y>>z>>trail;
            auto colour=side==0?apf:ppo;
            model(10+side*20,x,y,z,colour);
            if(trail)mark(idx++,Marker::SPHERE,x,y,.088,.116,.116,.103,colour);
        } else return 1;
    }
}
