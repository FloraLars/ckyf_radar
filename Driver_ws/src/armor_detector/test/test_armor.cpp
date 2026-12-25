#include <cassert>
#include "../src/armor_logic.hpp"
int main() {
  cv::Mat raw = (cv::Mat_<float>(7,4) <<
    96,96,96,96, 96,96,96,10, 48,48,48,48, 24,24,24,10,
    0,0,0,1, 0.9,0.8,0,0, 0,0,0.7,0);
  auto p = radar::decode_plates(raw,{30,40,384,192});
  assert(p.size()==2 && p[0].rect==cv::Rect(174,112,96,48));
  assert(p[0].color==1 && p[1].color==2);
  std::optional<radar::Armor> best;
  radar::consider(best,p[0],{5,1});
  radar::consider(best,p[0],{3,0.31f});
  assert(!best);
  radar::consider(best,p[0],{4,0.8f});
  assert(best && best->label()=="R7");
  radar::consider(best,p[1],{0,0.99f});
  assert(best->label()=="B1");
  radar::consider(best,{{},0,1},{2,1});
  assert(best->label()=="G3");
}
