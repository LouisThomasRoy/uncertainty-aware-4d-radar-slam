/**
 * accumulate_radar.cpp
 *
 * C++ port of accumulate_radar_xrio.py  –  exact algorithmic match.
 *
 * Key speed-ups vs the Python original:
 *   • Compiled Eigen for all SE(3) / 6×6 matrix operations  (~100× per op)
 *   • OpenMP parallelises the inner buffer loop              (~N_threads×)
 *   • Faster rosbag C++ I/O (no Python GIL / serialisation overhead)
 *   • Pre-allocated memory; no per-message Python object creation
 *
 * Expected: 40 min–2 h (Python) → 30–90 s (C++ / 8-core machine).
 *
 * Usage:
 *   cd <dataset_dir>
 *   rosrun radar_accumulator accumulate_radar \
 *          $(rospack find radar_accumulator)/config/default.yaml
 *
 * Optional key=value overrides after the YAML path:
 *   data_bag=my_data.bag  odom_bag=my_odom.bag  output_bag=out.bag
 */

#include <ros/time.h>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Header.h>

#include <yaml-cpp/yaml.h>

#include <Eigen/Dense>
#include <Eigen/Eigenvalues>

#ifdef _OPENMP
#include <omp.h>
#endif

#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstring>
#include <deque>
#include <iomanip>
#include <iostream>
#include <map>
#include <string>
#include <sys/stat.h>
#include <vector>

// ============================================================================
// Eigen type aliases
// ============================================================================
using Mat4d = Eigen::Matrix4d;
using Mat3d = Eigen::Matrix3d;
using Vec3d = Eigen::Vector3d;
using Mat6d = Eigen::Matrix<double, 6, 6>;

// ============================================================================
// Configuration
// ============================================================================
struct RadarExtrinsic {
    Vec3d pos{0, 0, 0};
    Vec3d rpy{0, 0, 0};   // roll, pitch, yaw (sxyz)
};

struct Config {
    // Bag paths
    std::string data_bag   = "data_ros1.bag";
    std::string odom_bag   = "xrio_output_cov2.bag";
    std::string output_bag = "accumulated_bags/accumulated_2s_cov.bag";

    // Topics
    std::vector<std::string> radar_topics = {"/radar0", "/radar1", "/radar2"};
    std::string imu_topic        = "/imu_filtered";
    std::string imu_xrio_topic   = "/rio/imu_xrio";
    std::string odom_topic       = "/rio/odom";
    std::string output_radar_topic = "/radar/accumulated";

    // PointCloud2 field names to read from the input bag
    std::vector<std::string> field_names = {"x", "y", "z", "velocity", "cross_section"};

    // Processing
    double accumulation_window  = 2.0;
    bool   include_covariance   = true;
    bool   convert_db_to_linear = false;

    // IMU extrinsic in vehicle frame
    Vec3d vehicle_imu_pos{0.0, -0.13, 0.7125};
    Vec3d vehicle_imu_rpy{0.0,  0.0,  0.0};

    // Radar extrinsics
    std::map<std::string, RadarExtrinsic> radar_configs = {
        {"/radar0", {{ 0.76, 1.09, 0.84}, {0.0, 0.0, -1.047}}},
        {"/radar1", {{-0.76, 1.09, 0.84}, {0.0, 0.0,  1.047}}},
        {"/radar2", {{ 0.0,  1.50, 0.85}, {0.0, 0.0,  0.0  }}}
    };

    // Spherical noise model parameters (matches APDGICP in 4DRadarSLAM)
    double dist_var          = 0.86;
    double azimuth_var_deg   = 0.7;
    double elevation_var_deg = 1.0;
};

// ---------------------------------------------------------------------------
static Vec3d vecFromNode(const YAML::Node& n) {
    auto v = n.as<std::vector<double>>();
    return Vec3d(v[0], v[1], v[2]);
}

Config loadConfig(const std::string& yaml_path) {
    Config cfg;
    if (yaml_path.empty()) return cfg;

    YAML::Node Y;
    try { Y = YAML::LoadFile(yaml_path); }
    catch (const std::exception& e) {
        std::cerr << "[config] Could not open " << yaml_path << ": " << e.what() << "\n";
        return cfg;
    }

#define LOAD_STR(key)  if (Y[#key]) cfg.key = Y[#key].as<std::string>()
#define LOAD_DBL(key)  if (Y[#key]) cfg.key = Y[#key].as<double>()
#define LOAD_BOOL(key) if (Y[#key]) cfg.key = Y[#key].as<bool>()

    LOAD_STR(data_bag);
    LOAD_STR(odom_bag);
    LOAD_STR(output_bag);
    LOAD_STR(imu_topic);
    LOAD_STR(imu_xrio_topic);
    LOAD_STR(odom_topic);
    LOAD_STR(output_radar_topic);
    LOAD_DBL(accumulation_window);
    LOAD_BOOL(include_covariance);
    LOAD_BOOL(convert_db_to_linear);
    LOAD_DBL(dist_var);
    LOAD_DBL(azimuth_var_deg);
    LOAD_DBL(elevation_var_deg);

#undef LOAD_STR
#undef LOAD_DBL
#undef LOAD_BOOL

    if (Y["radar_topics"])
        cfg.radar_topics = Y["radar_topics"].as<std::vector<std::string>>();
    if (Y["field_names"])
        cfg.field_names  = Y["field_names"].as<std::vector<std::string>>();
    if (Y["vehicle_imu_pos"])
        cfg.vehicle_imu_pos = vecFromNode(Y["vehicle_imu_pos"]);
    if (Y["vehicle_imu_rpy"])
        cfg.vehicle_imu_rpy = vecFromNode(Y["vehicle_imu_rpy"]);

    if (Y["radar_configs"]) {
        cfg.radar_configs.clear();
        for (auto kv : Y["radar_configs"]) {
            RadarExtrinsic re;
            re.pos = vecFromNode(kv.second["pos"]);
            re.rpy = vecFromNode(kv.second["rpy"]);
            cfg.radar_configs[kv.first.as<std::string>()] = re;
        }
    }
    return cfg;
}

// ============================================================================
// SE(3) math utilities
// ============================================================================

/**
 * Build a 4×4 homogeneous SE(3) transform from a translation and
 * Euler angles in the static (extrinsic) XYZ convention  →  R = Rz * Ry * Rx.
 * Matches tf.transformations.euler_matrix(r, p, y, 'sxyz').
 */
static Mat4d buildTransform(const Vec3d& pos, const Vec3d& rpy) {
    double r = rpy(0), p = rpy(1), y = rpy(2);

    Mat3d Rx = Eigen::AngleAxisd(r, Vec3d::UnitX()).toRotationMatrix();
    Mat3d Ry = Eigen::AngleAxisd(p, Vec3d::UnitY()).toRotationMatrix();
    Mat3d Rz = Eigen::AngleAxisd(y, Vec3d::UnitZ()).toRotationMatrix();
    Mat3d R  = Rz * Ry * Rx;

    Mat4d T  = Mat4d::Identity();
    T.block<3,3>(0,0) = R;
    T.block<3,1>(0,3) = pos;
    return T;
}

/** 3×3 skew-symmetric matrix of v. */
static inline Mat3d skew(const Vec3d& v) {
    Mat3d S;
    S <<  0,    -v(2),  v(1),
          v(2),  0,    -v(0),
         -v(1),  v(0),  0;
    return S;
}

/**
 * 6×6 Adjoint of SE(3) element T.
 *   Ad(T) = [[C,       0],
 *            [[t]×C,  C]]
 * with xi layout  [phi (rotation), rho (translation)].
 */
static Mat6d se3Adjoint(const Mat4d& T) {
    const Mat3d C = T.block<3,3>(0,0);
    const Vec3d t = T.block<3,1>(0,3);

    Mat6d Ad = Mat6d::Zero();
    Ad.block<3,3>(0,0) = C;
    Ad.block<3,3>(3,0) = skew(t) * C;
    Ad.block<3,3>(3,3) = C;
    return Ad;
}

/**
 * Convert LEFT-perturbation covariance (x-RIO convention, ROS layout
 * [pos(0-2), att(3-5)]) → RIGHT-perturbation covariance
 * (Lie layout [phi(0-2), rho(3-5)]).
 *
 *   delta_xi_R = Ad(T_bar^{-1}) * delta_xi_L
 *   Sigma_R    = Ad(T^{-1}) * Sigma_L * Ad(T^{-1})^T
 */
static Mat6d leftToRightCov(const Mat6d& P_ros, const Mat4d& T_nav_body) {
    // Reorder: ROS [pos, att]  →  Lie [phi (att), rho (pos)]
    Mat6d P_lie = Mat6d::Zero();
    P_lie.block<3,3>(0,0) = P_ros.block<3,3>(3,3);  // att-att → phi-phi
    P_lie.block<3,3>(0,3) = P_ros.block<3,3>(3,0);  // att-pos → phi-rho
    P_lie.block<3,3>(3,0) = P_ros.block<3,3>(0,3);  // pos-att → rho-phi
    P_lie.block<3,3>(3,3) = P_ros.block<3,3>(0,0);  // pos-pos → rho-rho

    Mat6d Ad_inv = se3Adjoint(T_nav_body.inverse());
    return Ad_inv * P_lie * Ad_inv.transpose();
}

/**
 * Incremental right-perturbation covariance for the step k → k+1.
 * Approx:  Sigma_incr = P_right_{k+1} - P_right_k,  clamped to PSD.
 */
static Mat6d computeIncrementalRightCov(const Mat6d& P_ros_k,
                                         const Mat6d& P_ros_kp1,
                                         const Mat4d& T_k,
                                         const Mat4d& T_kp1) {
    Mat6d Sigma = leftToRightCov(P_ros_kp1, T_kp1) - leftToRightCov(P_ros_k, T_k);

    // Enforce PSD: clamp negative eigenvalues
    Eigen::SelfAdjointEigenSolver<Mat6d> eig(Sigma);
    return eig.eigenvectors()
         * eig.eigenvalues().cwiseMax(0.0).asDiagonal()
         * eig.eigenvectors().transpose();
}

// ============================================================================
// OdomInterpolator
// ============================================================================
struct OdomSample {
    double time;
    Mat4d  pose;     // T^{nav}_{body}  (4×4)
    Mat6d  cov_ros;  // 6×6 in ROS layout [pos(0-2), att(3-5)]
};

class OdomInterpolator {
public:
    std::vector<OdomSample> samples;

    void reserve(std::size_t n) { samples.reserve(n); }

    void addOdom(const nav_msgs::Odometry& msg) {
        OdomSample s;
        s.time = msg.header.stamp.toSec();

        const auto& p = msg.pose.pose.position;
        const auto& q = msg.pose.pose.orientation;
        Eigen::Quaterniond eq(q.w, q.x, q.y, q.z);
        eq.normalize();

        s.pose = Mat4d::Identity();
        s.pose.block<3,3>(0,0) = eq.toRotationMatrix();
        s.pose.block<3,1>(0,3) = Vec3d(p.x, p.y, p.z);

        for (int i = 0; i < 6; ++i)
            for (int j = 0; j < 6; ++j)
                s.cov_ros(i,j) = msg.pose.covariance[i*6+j];

        samples.push_back(s);
    }

    /** Index of nearest sample to query time, -1 if empty.  O(log N). */
    int getNearestIdx(double t) const {
        if (samples.empty()) return -1;

        // lower_bound gives first element with .time >= t
        auto it = std::lower_bound(samples.begin(), samples.end(), t,
            [](const OdomSample& s, double tt) { return s.time < tt; });

        if (it == samples.begin()) return 0;
        if (it == samples.end())   return static_cast<int>(samples.size()) - 1;

        auto after  = it;
        auto before = std::prev(it);
        return (after->time - t < t - before->time)
               ? static_cast<int>(std::distance(samples.begin(), after))
               : static_cast<int>(std::distance(samples.begin(), before));
    }

    const Mat4d* getPoseAtTime(double t) const {
        int idx = getNearestIdx(t);
        return (idx < 0) ? nullptr : &samples[idx].pose;
    }

    /**
     * Accumulate SE(3) trajectory covariance from t_src → t_ref using the
     * recursive Adjoint formula (Section 1.2 of WSD):
     *
     *   Σ_{k+n,k} = Σ_{k+1,k} + Ad(T_{k+1,k}) Σ_{k+2,k+1} Ad(T_{k+1,k})^T + …
     *
     * Returns: {T_ref_src, Sigma_xi}
     *   T_ref_src – accumulated relative transform  T^{ref}_{src}
     *   Sigma_xi  – 6×6 right-perturbation covariance [phi, rho]
     */
    std::pair<Mat4d, Mat6d>
    accumulateCovariance(double t_src, double t_ref) const {
        int idx_src = getNearestIdx(t_src);
        int idx_ref = getNearestIdx(t_ref);

        if (idx_src < 0 || idx_ref < 0)
            return {Mat4d::Identity(), Mat6d::Zero()};
        if (idx_src == idx_ref)
            return {Mat4d::Identity(), Mat6d::Zero()};

        // Build index range to iterate over consecutive pairs
        int i_begin, i_end;
        bool forward = (idx_src < idx_ref);
        if (forward) { i_begin = idx_src; i_end = idx_ref; }
        else          { i_begin = idx_ref; i_end = idx_src; }

        Mat6d Sigma_accum = Mat6d::Zero();
        Mat4d T_accum     = Mat4d::Identity();

        for (int k = i_begin, step = 0; k < i_end; ++k, ++step) {
            const Mat4d& T_k   = samples[k  ].pose;
            const Mat4d& T_kp1 = samples[k+1].pose;
            const Mat4d  T_step = T_kp1.inverse() * T_k;  // T_{k+1,k}

            Mat6d Sigma_step = computeIncrementalRightCov(
                samples[k].cov_ros, samples[k+1].cov_ros, T_k, T_kp1);

            if (step == 0) {
                Sigma_accum = Sigma_step;
                T_accum     = T_step;
            } else {
                Mat6d Ad = se3Adjoint(T_accum);
                Sigma_accum = Sigma_accum + Ad * Sigma_step * Ad.transpose();
                T_accum     = T_step * T_accum;
            }
        }

        if (!forward) {
            // We accumulated ref→src; invert to get src→ref
            T_accum = T_accum.inverse();
            Mat6d Ad_inv = se3Adjoint(T_accum);
            Sigma_accum  = Ad_inv * Sigma_accum * Ad_inv.transpose();
        }

        return {T_accum, Sigma_accum};
    }
};

// ============================================================================
// PointCloud2 helpers
// ============================================================================
struct FieldOffsets {
    std::vector<int> offsets;  // byte offset per field in field_names order
    bool valid = false;
};

static FieldOffsets getFieldOffsets(const sensor_msgs::PointCloud2& cloud,
                                    const std::vector<std::string>&  names) {
    FieldOffsets fo;
    fo.offsets.assign(names.size(), -1);

    for (int j = 0; j < static_cast<int>(names.size()); ++j) {
        for (const auto& f : cloud.fields) {
            if (f.name == names[j]) { fo.offsets[j] = static_cast<int>(f.offset); break; }
        }
    }
    fo.valid = std::all_of(fo.offsets.begin(), fo.offsets.end(),
                           [](int o) { return o >= 0; });
    return fo;
}

/**
 * Read N points from cloud into a flat double vector of stride `n_fields`.
 * NaN points in XYZ are skipped (skip_nans).
 * Returns the number of valid points written.
 */
static int readPointsFromCloud(const sensor_msgs::PointCloud2& cloud,
                                const FieldOffsets&              fo,
                                std::vector<double>&             out) {
    const int   nf   = static_cast<int>(fo.offsets.size());
    const int   nall = cloud.width * cloud.height;
    const auto* base = cloud.data.data();
    const uint32_t ps = cloud.point_step;

    out.clear();
    out.reserve(static_cast<std::size_t>(nall) * nf);

    int n_valid = 0;
    for (int i = 0; i < nall; ++i) {
        const uint8_t* row = base + static_cast<std::size_t>(i) * ps;

        float x, y, z;
        std::memcpy(&x, row + fo.offsets[0], 4);
        std::memcpy(&y, row + fo.offsets[1], 4);
        std::memcpy(&z, row + fo.offsets[2], 4);
        if (std::isnan(x) || std::isnan(y) || std::isnan(z)) continue;

        for (int j = 0; j < nf; ++j) {
            float v;
            std::memcpy(&v, row + fo.offsets[j], 4);
            out.push_back(static_cast<double>(v));
        }
        ++n_valid;
    }
    return n_valid;
}

/** Apply a 4×4 rigid transform to columns 0-2 (XYZ) of a flat double array.
 *  Other columns (velocity, intensity, …) are left unchanged.  Stride = 5. */
static void transformXYZ(std::vector<double>& pts, int n_pts, const Mat4d& T) {
    const Mat3d R = T.block<3,3>(0,0);
    const Vec3d t = T.block<3,1>(0,3);
    for (int i = 0; i < n_pts; ++i) {
        double* p = pts.data() + i * 5;
        const Vec3d q = R * Vec3d(p[0], p[1], p[2]) + t;
        p[0] = q(0);  p[1] = q(1);  p[2] = q(2);
    }
}

// ============================================================================
// Covariance computation
// ============================================================================

/**
 * 3×3 radar measurement covariance matching the APDGICP spherical noise model
 * from fast_apdgicp_impl.hpp.
 *   s_range     = dist * dist_var / 400
 *   s_azimuth   = dist * sin(az_deg °)
 *   s_elevation = dist * sin(el_deg °)
 *   C = R(az,el) * diag(sr², saz², sel²) * R(az,el)^T
 */
static Mat3d computeRadarMeasCov(const Vec3d& p,
                                  double dist_var,
                                  double az_deg,
                                  double el_deg) {
    const double dist = p.norm();
    if (dist < 1e-6) return Mat3d::Zero();

    const double s_r  = dist * dist_var / 400.0;
    const double s_az = dist * std::sin(az_deg * M_PI / 180.0);
    const double s_el = dist * std::sin(el_deg * M_PI / 180.0);

    // Beam-frame rotation: elevation around Y, then azimuth around Z
    const double elev = std::atan2(std::hypot(p(0), p(1)), p(2));
    const double azim = std::atan2(p(1), p(0));

    const double ce = std::cos(elev), se = std::sin(elev);
    const double ca = std::cos(azim), sa = std::sin(azim);

    Mat3d R_el;
    R_el <<  ce, 0, se,
              0, 1,  0,
            -se, 0, ce;

    Mat3d R_az;
    R_az << ca, -sa, 0,
            sa,  ca, 0,
             0,   0, 1;

    const Mat3d  R = R_az * R_el;
    const Vec3d  s(s_r, s_az, s_el);
    const Mat3d  A = R * s.asDiagonal();
    return A * A.transpose();
}

/**
 * 3×3 position covariance for a single point, from Section 1.3 of the WSD.
 *
 *   Σ_v = C * J * Σ_xi * J^T * C^T  +  C * Σ_sensor * C^T
 *
 * where  J(r̄) = [-r̄× | I₃]  (3×6, maps [phi; rho] → position error)
 * and    r̄ is the point position in the SOURCE IMU frame.
 */
static Mat3d computePointCov(const Vec3d& p_src,
                              const Mat6d& Sigma_xi,
                              const Mat3d& C_ref_src,
                              double dist_var,
                              double az_deg,
                              double el_deg) {
    Eigen::Matrix<double,3,6> J;
    J.block<3,3>(0,0) = -skew(p_src);
    J.block<3,3>(0,3) =  Mat3d::Identity();

    const Mat3d traj_cov   = C_ref_src * J * Sigma_xi * J.transpose() * C_ref_src.transpose();
    const Mat3d sensor_cov = C_ref_src * computeRadarMeasCov(p_src, dist_var, az_deg, el_deg)
                                       * C_ref_src.transpose();
    return traj_cov + sensor_cov;
}

// ============================================================================
// Buffer item
// ============================================================================
struct BufferItem {
    double               time;
    std::vector<double>  pts;   // flat [x,y,z,vel,cs] in IMU frame, stride=5
    int                  n_pts;
    std_msgs::Header     header;
    std::string          topic;
};

// ============================================================================
// Output cloud builder
// ============================================================================
static sensor_msgs::PointCloud2
buildOutputCloud(const std_msgs::Header&     hdr,
                 const std::string&          frame_id,
                 const std::vector<double>&  flat_pts,   // N × 5  [x,y,z,vel,cs]
                 const std::vector<double>&  flat_covs,  // N × 6  [cxx,cxy,cxz,cyy,cyz,czz]
                 int                         n_pts,
                 bool                        with_cov) {
    sensor_msgs::PointCloud2 msg;
    msg.header          = hdr;
    msg.header.frame_id = frame_id;
    msg.height          = 1;
    msg.width           = static_cast<uint32_t>(n_pts);
    msg.is_dense        = false;
    msg.is_bigendian    = false;

    const uint32_t n_fields  = with_cov ? 11u : 5u;
    const uint32_t pstep     = n_fields * 4u;
    msg.point_step = pstep;
    msg.row_step   = pstep * static_cast<uint32_t>(n_pts);

    auto add = [&](const std::string& name, uint32_t off) {
        sensor_msgs::PointField f;
        f.name     = name;
        f.offset   = off;
        f.datatype = sensor_msgs::PointField::FLOAT32;
        f.count    = 1;
        msg.fields.push_back(f);
    };
    add("x",        0);  add("y",  4); add("z",  8);
    add("velocity", 12); add("intensity", 16);
    if (with_cov) {
        add("cov_xx", 20); add("cov_xy", 24); add("cov_xz", 28);
        add("cov_yy", 32); add("cov_yz", 36); add("cov_zz", 40);
    }

    msg.data.resize(static_cast<std::size_t>(n_pts) * pstep, 0u);

    for (int i = 0; i < n_pts; ++i) {
        uint8_t* row = msg.data.data() + static_cast<std::size_t>(i) * pstep;
        for (int j = 0; j < 5; ++j) {
            float v = static_cast<float>(flat_pts[i*5 + j]);
            std::memcpy(row + j*4, &v, 4);
        }
        if (with_cov) {
            for (int j = 0; j < 6; ++j) {
                float v = static_cast<float>(flat_covs[i*6 + j]);
                std::memcpy(row + (5+j)*4, &v, 4);
            }
        }
    }
    return msg;
}

// ============================================================================
// Utility: create parent directories for a file path
// ============================================================================
static void ensureParentDirs(const std::string& filepath) {
    const std::size_t pos = filepath.rfind('/');
    if (pos == std::string::npos) return;
    const std::string dir = filepath.substr(0, pos);
    if (dir.empty()) return;
    // Use mkdir -p via system() – avoids a C++17 filesystem dependency
    const std::string cmd = "mkdir -p \"" + dir + "\"";
    if (system(cmd.c_str()) != 0) {
        std::cerr << "[warn] Could not create directory: " << dir << "\n";
    }
}

// ============================================================================
// main
// ============================================================================
int main(int argc, char** argv) {
    ros::Time::init();

    // Parse arguments: first positional = YAML path, then key=value overrides
    std::string config_path;
    if (argc > 1 && argv[1][0] != '-' && std::string(argv[1]).find('=') == std::string::npos)
        config_path = argv[1];

    Config cfg = loadConfig(config_path);

    for (int i = (config_path.empty() ? 1 : 2); i < argc; ++i) {
        std::string arg = argv[i];
        const auto  eq  = arg.find('=');
        if (eq == std::string::npos) continue;
        const auto  key = arg.substr(0, eq);
        const auto  val = arg.substr(eq + 1);
        if      (key == "data_bag"   || key == "--data-bag")   cfg.data_bag   = val;
        else if (key == "odom_bag"   || key == "--odom-bag")   cfg.odom_bag   = val;
        else if (key == "output_bag" || key == "--output-bag") cfg.output_bag = val;
    }

    // -----------------------------------------------------------------------
    // Print config summary
    // -----------------------------------------------------------------------
    std::cout << "\n=== radar_accumulator ===\n"
              << "  data_bag:   " << cfg.data_bag   << "\n"
              << "  odom_bag:   " << cfg.odom_bag   << "\n"
              << "  output_bag: " << cfg.output_bag << "\n"
              << "  window:     " << cfg.accumulation_window << " s\n"
              << "  covariance: " << (cfg.include_covariance ? "yes" : "no") << "\n";
#ifdef _OPENMP
    std::cout << "  OpenMP:     " << omp_get_max_threads() << " threads\n";
#else
    std::cout << "  OpenMP:     disabled (single-threaded)\n";
#endif
    std::cout << std::endl;

    // -----------------------------------------------------------------------
    // Precompute static transforms  T_imu_radar[topic]
    // -----------------------------------------------------------------------
    const Mat4d T_vehicle_imu  = buildTransform(cfg.vehicle_imu_pos, cfg.vehicle_imu_rpy);
    const Mat4d T_imu_vehicle  = T_vehicle_imu.inverse();

    std::map<std::string, Mat4d> T_imu_radar;
    for (const auto& kv : cfg.radar_configs)
        T_imu_radar[kv.first] = T_imu_vehicle * buildTransform(kv.second.pos, kv.second.rpy);

    // -----------------------------------------------------------------------
    // Phase 1: load odometry; copy imu_xrio messages → output bag
    // -----------------------------------------------------------------------
    std::cout << "Reading odometry from " << cfg.odom_bag << " ...\n";

    ensureParentDirs(cfg.output_bag);
    rosbag::Bag out_bag(cfg.output_bag, rosbag::bagmode::Write);

    OdomInterpolator interp;
    {
        rosbag::Bag odom_bag(cfg.odom_bag, rosbag::bagmode::Read);
        rosbag::View view(odom_bag,
            rosbag::TopicQuery({cfg.odom_topic, cfg.imu_xrio_topic}));

        for (const auto& m : view) {
            if (m.getTopic() == cfg.odom_topic) {
                auto msg = m.instantiate<nav_msgs::Odometry>();
                if (msg) interp.addOdom(*msg);
            } else if (m.getTopic() == cfg.imu_xrio_topic) {
                auto msg = m.instantiate<sensor_msgs::Imu>();
                if (msg) out_bag.write(m.getTopic(), m.getTime(), *msg);
            }
        }
    }
    std::cout << "  Loaded " << interp.samples.size() << " odom samples.\n";

    if (interp.samples.empty()) {
        std::cerr << "[error] No odometry loaded – check odom_topic and odom_bag path.\n";
        return 1;
    }

    // -----------------------------------------------------------------------
    // Phase 2: process data bag  (radar + IMU → output bag)
    // -----------------------------------------------------------------------
    std::cout << "Processing " << cfg.data_bag << " ...\n";

    std::vector<std::string> data_topics = cfg.radar_topics;
    data_topics.push_back(cfg.imu_topic);

    rosbag::Bag  data_bag(cfg.data_bag, rosbag::bagmode::Read);
    rosbag::View view(data_bag, rosbag::TopicQuery(data_topics));

    const long long total_msgs = static_cast<long long>(view.size());
    long long n_proc  = 0;
    long long n_out   = 0;

    std::map<std::string, FieldOffsets> fo_cache;  // per-topic field offsets
    std::deque<BufferItem> buffer;

    const auto t_wall_start = std::chrono::steady_clock::now();

    for (const auto& m : view) {
        ++n_proc;

        // Progress every 500 messages
        if (n_proc % 500 == 0) {
            const auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(
                std::chrono::steady_clock::now() - t_wall_start).count();
            const double pct = 100.0 * n_proc / total_msgs;
            std::cout << "\r  " << std::fixed << std::setprecision(1)
                      << pct << "%  (" << n_proc << "/" << total_msgs
                      << "  out:" << n_out
                      << "  " << elapsed << "s)    " << std::flush;
        }

        const std::string& topic = m.getTopic();

        // ── IMU: copy verbatim ──────────────────────────────────────────────
        if (topic == cfg.imu_topic) {
            auto msg = m.instantiate<sensor_msgs::Imu>();
            if (msg) out_bag.write(topic, m.getTime(), *msg);
            continue;
        }

        // ── Radar ──────────────────────────────────────────────────────────
        auto cloud = m.instantiate<sensor_msgs::PointCloud2>();
        if (!cloud) continue;

        // Cache field offsets (computed once per topic from first message)
        if (fo_cache.find(topic) == fo_cache.end()) {
            fo_cache[topic] = getFieldOffsets(*cloud, cfg.field_names);
            if (!fo_cache[topic].valid) {
                std::cerr << "\n[warn] Missing fields in " << topic
                          << " – skipping topic.\n";
                continue;
            }
        }
        const FieldOffsets& fo = fo_cache[topic];

        // Read and transform to IMU frame
        BufferItem item;
        item.time   = cloud->header.stamp.toSec();
        item.header = cloud->header;
        item.topic  = topic;
        item.n_pts  = readPointsFromCloud(*cloud, fo, item.pts);
        if (item.n_pts == 0) continue;

        // Optional dB → linear conversion for intensity (column 4)
        if (cfg.convert_db_to_linear) {
            for (int i = 0; i < item.n_pts; ++i)
                item.pts[i*5+4] = std::pow(10.0, item.pts[i*5+4] / 10.0);
        }

        // Static transform radar → IMU frame
        const auto tf_it = T_imu_radar.find(topic);
        if (tf_it == T_imu_radar.end()) continue;
        transformXYZ(item.pts, item.n_pts, tf_it->second);

        const double current_time = item.time;

        // ── Update sliding-window buffer ────────────────────────────────────
        buffer.push_back(std::move(item));

        // Prune items older than accumulation_window
        while (!buffer.empty() &&
               (current_time - buffer.front().time) > cfg.accumulation_window)
            buffer.pop_front();

        // Reference pose for this output frame
        const Mat4d* target_pose = interp.getPoseAtTime(current_time);
        if (!target_pose) continue;

        const Mat4d T_ref_world = target_pose->inverse();

        // ── Accumulate all buffer items (OpenMP parallel) ───────────────────
        const int n_buf = static_cast<int>(buffer.size());

        // Per-buffer-item results (sized before parallel region)
        std::vector<std::vector<double>> all_pts_out(n_buf);
        std::vector<std::vector<double>> all_covs_out(n_buf);

#pragma omp parallel for schedule(dynamic, 1) default(none)             \
    shared(buffer, interp, T_ref_world, all_pts_out, all_covs_out, cfg) \
    firstprivate(n_buf, current_time)
        for (int b = 0; b < n_buf; ++b) {
            const BufferItem& bi = buffer[static_cast<std::size_t>(b)];

            const Mat4d* src_pose = interp.getPoseAtTime(bi.time);
            if (!src_pose) continue;

            // Relative transform: source body → reference body
            const Mat4d T_ref_src = T_ref_world * (*src_pose);

            // Copy points into output slot, then transform XYZ
            all_pts_out[b] = bi.pts;
            transformXYZ(all_pts_out[b], bi.n_pts, T_ref_src);

            if (!cfg.include_covariance) continue;

            // Accumulate trajectory covariance src → ref
            const auto [/*unused*/ T_rel, Sigma_xi] =
                interp.accumulateCovariance(bi.time, current_time);

            // Replicates Python: if Sigma_xi == 0, skip entirely (incl. sensor cov)
            if (Sigma_xi.isZero(0.0)) continue;

            const Mat3d C_ref_src = T_ref_src.block<3,3>(0,0);

            all_covs_out[b].resize(static_cast<std::size_t>(bi.n_pts) * 6, 0.0);
            for (int i = 0; i < bi.n_pts; ++i) {
                const Vec3d p_src(bi.pts[i*5], bi.pts[i*5+1], bi.pts[i*5+2]);
                const Mat3d cov = computePointCov(
                    p_src, Sigma_xi, C_ref_src,
                    cfg.dist_var, cfg.azimuth_var_deg, cfg.elevation_var_deg);

                double* c = all_covs_out[b].data() + i * 6;
                c[0] = cov(0,0); c[1] = cov(0,1); c[2] = cov(0,2);
                c[3] = cov(1,1); c[4] = cov(1,2); c[5] = cov(2,2);
            }
        }

        // ── Flatten results and write output cloud ──────────────────────────
        int total_pts = 0;
        for (int b = 0; b < n_buf; ++b)
            if (!all_pts_out[b].empty())
                total_pts += static_cast<int>(all_pts_out[b].size()) / 5;

        if (total_pts == 0) continue;

        std::vector<double> final_pts, final_covs;
        final_pts.reserve(static_cast<std::size_t>(total_pts) * 5);
        if (cfg.include_covariance)
            final_covs.reserve(static_cast<std::size_t>(total_pts) * 6);

        for (int b = 0; b < n_buf; ++b) {
            if (all_pts_out[b].empty()) continue;
            final_pts.insert(final_pts.end(),
                             all_pts_out[b].begin(), all_pts_out[b].end());
            if (cfg.include_covariance) {
                const int np_b = static_cast<int>(all_pts_out[b].size()) / 5;
                if (!all_covs_out[b].empty()) {
                    final_covs.insert(final_covs.end(),
                                      all_covs_out[b].begin(), all_covs_out[b].end());
                } else {
                    // Zero covariance (same-frame item or no sigma data)
                    final_covs.resize(final_covs.size() + np_b * 6, 0.0);
                }
            }
        }

        const auto out_cloud = buildOutputCloud(
            cloud->header, "imu_link",
            final_pts, final_covs, total_pts, cfg.include_covariance);

        out_bag.write(cfg.output_radar_topic, m.getTime(), out_cloud);
        ++n_out;
    }

    out_bag.close();
    data_bag.close();

    const auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(
        std::chrono::steady_clock::now() - t_wall_start).count();

    std::cout << "\n\nDone. " << n_out << " clouds written → " << cfg.output_bag
              << "  (" << elapsed << " s)\n";
    return 0;
}
