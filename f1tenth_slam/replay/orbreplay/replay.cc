// Offline ORB-SLAM3 replay of an exported f1tenth recording (same vendored ORB-SLAM3 as the car).
//   orbreplay <vocab> <settings.yaml> <dataset_dir> <out_dir> <stereo|stereo_inertial> <speed>
// dataset_dir: frames.csv (t_ns,left_png,right_png), imu.csv (t_ns,gx,gy,gz,ax,ay,az), zed_imu frame.
// speed: playback factor vs real time (1 = real time, 0.5 = half speed).
#include <System.h>

#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <thread>
#include <opencv2/imgcodecs.hpp>

struct FrameRow { uint64_t t; std::string left, right; };

int main(int argc, char** argv) {
    if (argc < 7) { std::cerr << "usage: orbreplay vocab settings dataset out stereo|stereo_inertial speed\n"; return 1; }
    const std::string ds = argv[3], out = argv[4], mode = argv[5];
    const double speed = std::stod(argv[6]);
    const bool inertial = mode == "stereo_inertial";

    std::vector<FrameRow> frames;
    { std::ifstream f(ds + "/frames.csv"); std::string line;
      while (std::getline(f, line)) { std::stringstream ss(line); FrameRow r; std::string t;
        std::getline(ss, t, ','); std::getline(ss, r.left, ','); std::getline(ss, r.right, ',');
        r.t = std::stoull(t); frames.push_back(r); } }
    std::vector<ORB_SLAM3::IMU::Point> imu;
    { std::ifstream f(ds + "/imu.csv"); std::string line;
      while (std::getline(f, line)) { std::stringstream ss(line); std::string v[7];
        for (auto& s : v) std::getline(ss, s, ',');
        imu.emplace_back(std::stof(v[4]), std::stof(v[5]), std::stof(v[6]), std::stof(v[1]), std::stof(v[2]), std::stof(v[3]),
                         std::stoull(v[0]) * 1e-9); } }
    std::cerr << "frames " << frames.size() << " imu " << imu.size() << " mode " << mode << " speed " << speed << "\n";

    ORB_SLAM3::System slam(argv[1], argv[2], inertial ? ORB_SLAM3::System::IMU_STEREO : ORB_SLAM3::System::STEREO, false);

    std::ofstream track(out + "/tracking.csv");
    size_t ii = 0;
    const auto wall0 = std::chrono::steady_clock::now();
    for (size_t k = 0; k < frames.size(); ++k) {
        const double t = frames[k].t * 1e-9;
        std::vector<ORB_SLAM3::IMU::Point> meas;
        while (ii < imu.size() && imu[ii].t <= t) meas.push_back(imu[ii++]);
        if (inertial && meas.empty()) continue;   // same guard as the car's wrapper
        cv::Mat l = cv::imread(ds + "/" + frames[k].left, cv::IMREAD_GRAYSCALE);
        cv::Mat r = cv::imread(ds + "/" + frames[k].right, cv::IMREAD_GRAYSCALE);
        const auto a = std::chrono::steady_clock::now();
        Sophus::SE3f Tcw = inertial ? slam.TrackStereo(l, r, t, meas) : slam.TrackStereo(l, r, t);
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - a).count();
        const Sophus::SE3f Twc = Tcw.inverse();
        track << std::setprecision(19) << frames[k].t << "," << slam.GetTrackingState() << "," << ms << ","
              << Twc.translation().x() << "," << Twc.translation().y() << "," << Twc.translation().z() << "\n";
        if (speed > 0) {   // pace against the recording's clock
            const double rec = (frames[k].t - frames[0].t) * 1e-9 / speed;
            std::this_thread::sleep_until(wall0 + std::chrono::duration<double>(rec));
        }
    }
    slam.Shutdown();
    slam.SaveTrajectoryEuRoC(out + "/frames_euroc.txt");   // every frame, relative to the biggest map's first KF

    std::ofstream kf(out + "/keyframes.csv"), mp(out + "/mappoints.csv");
    kf << std::setprecision(19); mp << std::setprecision(9);
    auto* atlas = slam.GetAtlas();
    auto* current = atlas->GetCurrentMap();
    for (auto* map : atlas->GetAllMaps()) {
        const int cur = map == current;
        for (auto* k : map->GetAllKeyFrames()) {
            if (!k || k->isBad()) continue;
            const Sophus::SE3f T = k->GetPoseInverse();
            const auto q = T.unit_quaternion();
            kf << map->GetId() << "," << cur << "," << k->mnId << "," << static_cast<uint64_t>(k->mTimeStamp * 1e9) << ","
               << T.translation().x() << "," << T.translation().y() << "," << T.translation().z() << ","
               << q.x() << "," << q.y() << "," << q.z() << "," << q.w() << "\n";
        }
        for (auto* p : map->GetAllMapPoints()) {
            if (!p || p->isBad()) continue;
            const Eigen::Vector3f w = p->GetWorldPos();
            mp << map->GetId() << "," << cur << "," << w.x() << "," << w.y() << "," << w.z() << "," << p->Observations() << "\n";
        }
    }
    std::cerr << "maps " << atlas->GetAllMaps().size() << " done\n";
    return 0;
}
