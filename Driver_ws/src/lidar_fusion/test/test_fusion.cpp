#include <cassert>
#include "lidar_fusion/fusion.hpp"
#include <sensor_msgs/point_cloud2_iterator.hpp>
using namespace lidar_fusion;
int main() {
  Cloud cloud;
  cloud.header.frame_id="rm_frame";
  cloud.header.stamp.sec=10;
  sensor_msgs::PointCloud2Modifier mod(cloud);
  mod.setPointCloud2FieldsByString(1,"xyz");
  mod.resize(4);
  sensor_msgs::PointCloud2Iterator<float> it(cloud,"x");
  for(float x : {2.f,3.5f,NAN,30.f}) {
    it[0]=x; it[1]=4; it[2]=0.5; ++it;
  }
  Fusion fusion;
  assert(fusion.update(std::make_shared<Cloud>(cloud),10.01));
  Positions pos(4);
  std::vector<Observation> cars{{0,9,0,.9,{2.1,4,0}}, {1,8,5,.9,{1,4,0}},
                                {2,7,0,.5,{2.2,4,0}}, {3,6,10,.95,{2,4,0}}};
  auto msg=fusion.match(cars,10.05,pos,false,10.11);
  assert(msg.detections.size()==2 && pos[0] && pos[1] && !pos[2] && !pos[3]);
  assert(pos[0]->x==3.5 && pos[1]->x==2 && msg.detections[0].id=="9");
  assert(fusion.match(cars,10.10,pos,false,10.11).detections.empty() && !pos[0]);
  cars.erase(cars.begin(),cars.begin()+3);
  msg=fusion.match(cars,10.05,pos,true,10.11);
  assert(msg.detections.size()==1 && msg.detections[0].results[0].hypothesis.class_id=="G1");
  assert(pos[3] && *pos[3]==cv::Point3d(26,11,.5));
  cars[0].ray.x=5.01;
  assert(fusion.match(cars,10.05,pos,false,10.11).detections.empty());
  cars[0].ray.x=5;
  assert(fusion.match(cars,10.05,pos,false,10.11).detections.size()==1);
  auto send = [&](int ms,double received) {
    cloud.header.stamp.nanosec=ms*1000000;
    auto ptr=std::make_shared<Cloud>(cloud);
    assert(fusion.update(ptr,received));
    return ptr;
  };
  auto late=send(300,10.31);
  auto closest=send(200,10.32);
  assert(fusion.nearest(10.21,10.33)==closest);
  assert(fusion.nearest(10.29,10.33)==late);
  assert(fusion.nearest(10.19,10.33)==closest);
  assert(!fusion.nearest(10.39,10.40));
  assert(!fusion.nearest(10.29,10.81));
  cloud.header.stamp.sec=0;
  auto fallback=send(0,11);
  assert(fusion.nearest(11,11)==fallback);
  assert(!fusion.nearest(11,9));
  cloud.header.frame_id="livox_frame";
  assert(!fusion.update(std::make_shared<Cloud>(cloud),10));
  cloud.header.frame_id="rm_frame";
  cloud.data.pop_back();
  send(0,10.1);
  assert(fusion.match(cars,10.1,pos,false,10.1).detections.empty());
  Fusion small(2);
  for (double t : {11.,11.05,11.1}) small.update(fallback,t);
  assert(!small.nearest(10.96,11.1));
  assert(small.nearest(11.05,11.1)==fallback);
}
