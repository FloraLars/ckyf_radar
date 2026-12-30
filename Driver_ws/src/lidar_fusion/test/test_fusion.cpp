#include <cstdio>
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
  Diagnostics diag;
  std::vector<Observation> tracks{{0,1001,-1,.21,{2.1,4,0}}, {1,31,-1,.8,{3.6,4,0}},
                                   {2,57,-1,.9,{8,4,0}}};
  msg=fusion.match(tracks,10.10,pos,false,10.11,Mode::Track,&diag);
  assert(msg.detections.empty() && !fusion.offset_ms() && diag.nearest_ms);
  assert(std::abs(*diag.nearest_ms+100)<1e-6 && diag.comparisons[0].point);
  assert(std::string(diag.status)=="time_gate");
  msg=fusion.match(tracks,10.05,pos,false,10.11,Mode::Track,&diag);
  assert(msg.detections.size()==2 && pos[0] && pos[1] && !pos[2]);
  assert(msg.detections[0].id=="1001" && msg.detections[0].results[0].hypothesis.class_id=="track_1001");
  assert(std::abs(diag.comparisons[0].distance-.1)<1e-6);
  assert(std::string(diag.comparisons[2].reason)=="distance_gate");
  tracks[1].track=1001;
  assert(fusion.match(tracks,10.05,pos,false,10.11,Mode::Track).detections.size()==1);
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

  Fusion delayed(3);
  auto queue = [&](double stamp, uint64_t seq) {
    delayed.enqueue({stamp,seq,4,1,true,true,tracks});
  };
  auto cluster = [&](unsigned ms, double arrival) {
    auto c = std::make_shared<Cloud>(*closest);
    c->header.stamp.sec=20;
    c->header.stamp.nanosec=ms*1000000;
    assert(delayed.update(c,arrival));
  };
  cluster(100,20.22);
  queue(20.22,1);
  queue(20.28,2);
  assert(!delayed.takeReady(20.32,.20));
  cluster(200,20.33);
  auto first = delayed.takeReady(20.33,.20);
  assert(first && first->seq==1);
  auto result = delayed.match(first->observations,first->stamp,pos,false,20.33,Mode::Track);
  assert(result.header.stamp.nanosec==220000000 && result.detections.size()==1);
  auto second = delayed.takeReady(20.33,.20);
  assert(second && second->seq==2); // Exactly -80 ms is accepted.
  assert(!delayed.takeReady(20.33,.20));
  queue(20.281,3);
  assert(!delayed.takeReady(20.40,.20));
  auto expired=delayed.takeReady(20.49,.20);
  assert(expired && expired->seq==3);
  assert(delayed.match(expired->observations,expired->stamp,pos,false,20.49,Mode::Track).detections.empty());
  delayed.reset();
  for (int i=0;i<4;++i) queue(21+i*.01,i);
  auto oldest=delayed.takeReady(21.25,.20);
  assert(oldest && oldest->seq==1);
  assert(!delayed.takeReady(19,.20)); // ROS time moved backward.
  queue(22,5);
  delayed.reset();
  assert(!delayed.takeReady(22.5,.20));

  // 15 Hz camera, 10 Hz lidar. Image processing takes 50 ms, clouds arrive 120 ms late.
  auto replay = [&](double wait) {
    Fusion sync;
    int next=0, published=0, hits=0;
    for (int i=0;i<154;++i) {
      const double stamp=100+i/15.;
      const double now=stamp+.05;
      while (100+next*.1+.12<=now) {
        auto c=std::make_shared<Cloud>(*closest);
        c->header.stamp.sec=100+next/10;
        c->header.stamp.nanosec=(next%10)*100000000;
        assert(sync.update(c,now));
        ++next;
      }
      if (i<150) sync.enqueue({stamp,uint64_t(i),4,1,true,true,tracks});
      while (auto frame=sync.takeReady(now,wait)) {
        assert(frame->seq==uint64_t(published));
        ++published;
        auto out=sync.match(frame->observations,frame->stamp,pos,false,now,Mode::Track);
        if (!out.detections.empty()) {
          assert(sync.offset_ms() && std::abs(*sync.offset_ms())<=80.001);
          ++hits;
        }
      }
    }
    assert(published==150);
    return hits;
  };
  const int immediate=replay(0), buffered=replay(.2);
  std::printf("Synthetic matched frames: immediate=%d buffered=%d total=150\n",immediate,buffered);
  assert(buffered==150 && immediate<buffered);
}
