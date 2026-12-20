#include "position_buffer/buffer.hpp"
using namespace positions;
#define CHECK(x) do { if (!(x)) return __LINE__; } while (false)
int main() {
  Buffer b(false);
  auto a = std::make_shared<Frame>(make_frame(10,false));
  add_projection(*a,1,2,3,"B1",0.9);
  add_projection(*a,NAN,2,3,"R1",0.9);
  CHECK(a->detections.size()==1 && a->detections[0].id.empty());
  CHECK(a->detections[0].results[0].pose.pose.position.y==2);
  CHECK(b.update(1,a,10.1));
  auto s=b.snapshot(10.1);
  CHECK(!s[0] && s[1]==a && !s[2]);
  auto empty=std::make_shared<Frame>(make_frame(10.2,false));
  CHECK(b.update(2,empty,10.2) && b.update(0,a,10.2));
  CHECK(b.update(1,empty,10.2) && !b.update(1,a,10.2));
  CHECK(!b.update(2,std::make_shared<Frame>(make_frame(10.2,true)),10.2));
  s=b.snapshot(10.4);
  CHECK(!s[0] && s[1]==empty && s[2]==empty);
  CHECK(!b.snapshot(11)[1] && !b.update(1,a,11));
}
