// Round-trip test for human_xy_localizer.cpp — mirrors the Python test so the two
// implementations cannot silently diverge.
//
//   g++ -std=c++17 -Isrc src/human_xy_localizer_test.cpp -o /tmp/hl && /tmp/hl

#include <cmath>
#include <cstdio>

#include "human_xy_localizer.cpp"

using namespace roxx_survivor;  // NOLINT

namespace {
int g_fail = 0;
void ck(bool c, const char *w, int l) { if (!c) { std::printf("FAIL(%d): %s\n", l, w); ++g_fail; } }
#define CHECK(c) ck((c), #c, __LINE__)
#define NEAR(a,b,t) ck(std::abs((a)-(b))<=(t), #a "~=" #b, __LINE__)

const Intrinsics K{};

void test_round_trip() {
  for (double yaw_deg : {0.0, 37.0, 90.0, 180.0, -125.0}) {
    for (double tilt_deg : {0.0, 15.0, 30.0}) {
      const CameraPose cam{0.5, 0.5, 1.0, yaw_deg * M_PI / 180.0, tilt_deg * M_PI / 180.0};
      // a point 3 m in front of the camera, 1 m to its right, 0.6 m below
      const double fwd = 3.0, right = 1.0, down = 0.6;
      const double cy = std::cos(cam.yaw), sy = std::sin(cam.yaw);
      const double ct = std::cos(cam.pitch_down), st = std::sin(cam.pitch_down);
      const double zx[3] = {cy*ct, sy*ct, -st};
      const double xx[3] = {sy, -cy, 0.0};
      const double yx[3] = {zx[1]*xx[2]-zx[2]*xx[1], zx[2]*xx[0]-zx[0]*xx[2], zx[0]*xx[1]-zx[1]*xx[0]};
      const double px = cam.x + right*xx[0] + down*yx[0] + fwd*zx[0];
      const double py = cam.y + right*xx[1] + down*yx[1] + fwd*zx[1];
      const double pz = cam.z + right*xx[2] + down*yx[2] + fwd*zx[2];
      double u=0,v=0,zc=0;
      CHECK(project(px,py,pz,cam,K,&u,&v,&zc));
      const Localised loc = deproject(u,v,zc,cam,K);
      CHECK(loc.valid);
      NEAR(loc.x, px, 1e-9);
      NEAR(loc.y, py, 1e-9);
      NEAR(loc.z, pz, 1e-9);
    }
  }
}

void test_slant_range_bug_is_detectable() {
  // 60 deg off-axis, 3 m slant range: using the range as Z shifts the tag > 1 m.
  const CameraPose cam{0, 0, 0.75, 0.0, 0.0};
  const double ang = M_PI / 3.0, rng = 3.0;
  const double tx = rng * std::cos(ang), ty = rng * std::sin(ang);
  double u=0,v=0,zc=0;
  CHECK(project(tx,ty,0.0,cam,K,&u,&v,&zc));
  const Localised good = deproject(u,v,zc,cam,K);
  const Localised bad  = deproject(u,v,rng,cam,K);
  CHECK(std::hypot(good.x-good.y*0 - tx, good.y - ty) < 1e-6);
  CHECK(std::hypot(good.x-bad.x, good.y-bad.y) > 1.0);
}

void test_mount_offset_moves_the_camera() {
  const CameraPose a = CameraPose::from_drone(2,2,0,0.8,0.10,0.02,0.2618);
  NEAR(a.x, 2.10, 1e-12);
  NEAR(a.y, 2.02, 1e-12);
}

void test_behind_camera_rejected() {
  double u=0,v=0,zc=0;
  const CameraPose cam{0,0,1.0,0.0,0.0};
  CHECK(!project(-2.0, 0.0, 1.0, cam, K, &u, &v, &zc));
}

void test_invalid_depth_rejected() {
  const CameraPose cam{0,0,1.0,0.0,0.0};
  CHECK(!deproject(320,240,0.0,cam,K).valid);
  CHECK(!deproject(320,240,-1.0,cam,K).valid);
  CHECK(!deproject(320,240,std::nan(""),cam,K).valid);
}
}  // namespace

int main() {
  test_round_trip();
  test_slant_range_bug_is_detectable();
  test_mount_offset_moves_the_camera();
  test_behind_camera_rejected();
  test_invalid_depth_rejected();
  if (g_fail == 0) { std::printf("PASS: all human_xy_localizer tests\n"); return 0; }
  std::printf("%d FAILURE(S)\n", g_fail);
  return 1;
}
