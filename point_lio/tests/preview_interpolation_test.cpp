#include "preview_interpolation.hpp"
#include <cassert>
int main() {
    using sunray_preview::Pose;
    Eigen::Vector3d world;
    const Eigen::Quaterniond identity=Eigen::Quaterniond::Identity();
    const Eigen::Quaterniond turn(Eigen::AngleAxisd(3.141592653589793/2, Eigen::Vector3d::UnitZ()));
    std::vector<Pose> poses{{1,identity,{0,0,0}}, {1.1,turn,{1,0,0}}};
    // Correct simultaneous translation and rotation; a final-pose transform would fail.
    assert(sunray_preview::transform(poses,1.05,{1,0,0},world));
    assert((world-Eigen::Vector3d(.5+std::sqrt(.5),std::sqrt(.5),0)).norm()<1e-8);
    assert(!sunray_preview::transform(poses,.9,{1,0,0},world));
    assert(!sunray_preview::transform(poses,1.2,{1,0,0},world));
    poses.back().time=2;
    assert(!sunray_preview::transform(poses,1.5,{1,0,0},world));
    poses={{1,identity,{1,2,3}},{1.05,identity,{1,2,3}}};
    assert(sunray_preview::transform(poses,1.025,{1,0,0},world));
    assert((world-Eigen::Vector3d(2,2,3)).norm()<1e-8);
}
