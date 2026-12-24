// 녹화하거나 지어낸 costmap을 같은 검사에 넣어 보는 도구. 줄마다 하나씩 읽고 check마다 한 줄을 찍는다.
//   body N x y ...          몸 다각형
//   grid res ox oy W H N 칸번호 ...   막힌 칸
//   check x y yaw K (x y yaw)*K      지금 자리와 앞으로 지날 자리
//   reset
#include <cstdlib>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include "pode_touch_guard/touch.hpp"

int main()
{
  using namespace pode_touch_guard;  // NOLINT
  std::unique_ptr<Touch> touch;
  std::vector<unsigned char> cost;
  Grid grid{};
  std::string word;
  while (std::cin >> word) {
    std::size_t n = 0;
    if (word == "body") {
      std::cin >> n;
      std::vector<Point> p(n);
      for (auto & q : p) {std::cin >> q.x >> q.y;}
      const char * noise = std::getenv("TOUCH_NOISE");
      touch = std::make_unique<Touch>(p, noise ? std::atof(noise) : Touch::kNoise);
    } else if (word == "grid") {
      std::cin >> grid.res >> grid.ox >> grid.oy >> grid.width >> grid.height >> n;
      cost.assign(static_cast<std::size_t>(grid.width) * grid.height, 0);
      for (std::size_t i = 0, k = 0; i < n; ++i) {
        std::cin >> k;
        cost.at(k) = 254;
      }
      grid.cost = cost.data();
    } else if (word == "check") {
      Pose now{};
      std::cin >> now.x >> now.y >> now.yaw >> n;
      std::vector<Pose> ahead(n);
      for (auto & q : ahead) {std::cin >> q.x >> q.y >> q.yaw;}
      const std::string why = touch->check(grid, now, ahead);
      std::cout << touch->faces() << ' ' << touch->loose() << ' ' << (why.empty() ? "ok" : why)
                << '\n';
    } else if (word == "reset") {
      touch->reset();
    }
  }
  return 0;
}
