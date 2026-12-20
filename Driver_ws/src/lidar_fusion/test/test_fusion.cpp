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
  CV_Assert(fusion.update(cloud,10.01));
  Positions pos(4);
  std::vector<Observation> cars{{0,9,0,.9,{2.1,4,0}}, {1,8,5,.9,{1,4,0}},
                                {2,7,0,.5,{2.2,4,0}}, {3,6,10,.95,{2,4,0}}};
  auto msg=fusion.match(cars,10.1,pos);
  CV_Assert(msg.detections.size()==2 && pos[0] && pos[1] && !pos[2] && !pos[3]);
  CV_Assert(pos[0]->x==3.5 && pos[1]->x==2 && msg.detections[0].id=="9");
  CV_Assert(fusion.match(cars,10.21,pos).detections.empty() && !pos[0]);
  cars.erase(cars.begin(),cars.begin()+3);
  msg=fusion.match(cars,10.1,pos,true);
  CV_Assert(msg.detections.size()==1 && msg.detections[0].results[0].hypothesis.class_id=="G1");
  CV_Assert(pos[3] && *pos[3]==cv::Point3d(26,11,.5));
  cars[0].ray.x=5.01;
  CV_Assert(fusion.match(cars,10.1,pos).detections.empty());
  cars[0].ray.x=5;
  CV_Assert(fusion.match(cars,10.1,pos).detections.size()==1);
  cloud.header.stamp.sec=9;
  CV_Assert(fusion.update(cloud,10.1) && fusion.match(cars,10.1,pos).detections.empty());
  cloud.header.stamp.sec=0;
  CV_Assert(fusion.update(cloud,10.1) && fusion.match(cars,10.1,pos).detections.size()==1);
  CV_Assert(fusion.match(cars,10.31,pos).detections.empty());
  cloud.header.frame_id="livox_frame";
  CV_Assert(!fusion.update(cloud,10.1));
  cloud.header.frame_id="rm_frame";
  cloud.data.pop_back();
  CV_Assert(!fusion.update(cloud,10.1) && fusion.match(cars,10.1,pos).detections.empty());
}
