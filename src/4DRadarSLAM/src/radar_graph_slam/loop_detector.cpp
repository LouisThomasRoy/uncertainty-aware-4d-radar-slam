#include <radar_graph_slam/loop_detector.hpp>

#include <pcl/features/normal_3d_omp.h>

using namespace std;

Eigen::Vector3d R2ypr_(const Eigen::Matrix3d& R) {
  Eigen::Vector3d n = R.col(0);
  Eigen::Vector3d o = R.col(1);
  Eigen::Vector3d a = R.col(2);

  Eigen::Vector3d ypr(3);
  double y = atan2(n(1), n(0));
  double p = atan2(-n(2), n(0) * cos(y) + n(1) * sin(y));
  double r = atan2(a(0) * sin(y) - a(1) * cos(y), -o(0) * sin(y) + o(1) * cos(y));
  ypr(0) = y;
  ypr(1) = p;
  ypr(2) = r;

  return ypr;
}

double limit_value(int value, int min_, int max_){
    if (value < min_)
        return min_;
    else if (value > max_)
        return max_;
    else return value;
}

Eigen::Vector3d monoToRainbow(int value){
    double k = 4.65454545454;
    double blue = limit_value(- k * (value - 140), 0, 255);
    double green, red;
    if (value < 30){
        green = 0;
        red = limit_value(- k * (value - 30), 0, 255);
    }
    else if (value < 140){
        green = limit_value(k * (value - 30), 0, 255);
        red = 0;
    }
    else {
        green = limit_value(- k * (value - 250), 0, 255);
        red = limit_value(k * (value - 140), 0, 255);
    }
    return Eigen::Vector3d(blue, green, red);
}

namespace radar_graph_slam {

LoopDetector::LoopDetector(ros::NodeHandle& pnh) {
    enable_pf = pnh.param<bool>("enable_pf", true);
    enable_odom_check = pnh.param<bool>("enable_odom_check", true);

    distance_thresh = pnh.param<double>("distance_thresh", 5.0);
    accum_distance_thresh = pnh.param<double>("accum_distance_thresh", 8.0);
    min_loop_interval_dist = pnh.param<double>("min_loop_interval_dist", 5.0);

    fitness_score_max_range = pnh.param<double>("fitness_score_max_range", std::numeric_limits<double>::max());
    fitness_score_thresh = pnh.param<double>("fitness_score_thresh", 0.5);

    enable_localizability_gate_    = pnh.param<bool>("enable_localizability_gate", false);
    localizability_min_eigenvalue_ = pnh.param<double>("localizability_min_eigenvalue", 0.01);
    localizability_k_neighbors_    = pnh.param<int>("localizability_k_neighbors", 20);

    // Adaptive loop-candidate search ellipse bases
    loop_candidate_radius_base_   = pnh.param<double>("loop_candidate_radius_base", 10.0);
    loop_candidate_radius_base_z_ = pnh.param<double>("loop_candidate_radius_base_z", 10.0);
    loop_last_edge_radius_base_   = pnh.param<double>("loop_last_edge_radius_base", 3.0);

    odom_drift_xy = pnh.param<double>("odometry_drift_xy", 0.05);
    odom_drift_z = pnh.param<double>("odometry_drift_z", 0.20);
    drift_scale_xy = pnh.param<double>("odometry_drift_scale_xy", 2.0);
    drift_scale_z = pnh.param<double>("odometry_drift_scale_z", 2.0);

    max_baro_difference = pnh.param<double>("max_baro_difference", 3.0);
    max_yaw_difference = pnh.param<double>("max_yaw_difference", 45.0);

    // Start(s) of the loop registration: identity, the relative pose of the two
    // keyframes in the current graph, or both (the lower fitness score is kept).
    const std::string guess = pnh.param<std::string>("loop_closure_initial_guess", "identity_and_graph");
    guess_identity_ = guess == "identity" || guess == "identity_and_graph";
    guess_graph_    = guess == "graph"    || guess == "identity_and_graph";
    if (!guess_identity_ && !guess_graph_) {
        ROS_ERROR("unknown loop_closure_initial_guess '%s', using identity_and_graph", guess.c_str());
        guess_identity_ = guess_graph_ = true;
    }

    double sc_dist_thresh = pnh.param<double>("sc_dist_thresh", 0.3);
    double sc_azimuth_range = pnh.param<double>("sc_azimuth_range", 56.5);
    int    sc_num_ring = pnh.param<int>("sc_num_ring", 40);
    int    sc_num_sector = pnh.param<int>("sc_num_sector", 20);
    double sc_max_radius = pnh.param<double>("sc_max_radius", 80.0);
    double sc_lidar_height = pnh.param<double>("sc_lidar_height", 1.2);

    registration = select_registration_method(pnh);

    // Loop Closure Parameters
    pnh.param<int>("lio_sam/historyKeyframeSearchNum", historyKeyframeSearchNum, 25);
    historyKeyframeFitnessScore = pnh.param<float>("historyKeyframeFitnessScore", 6);
    odom_check_trans_thresh = pnh.param<double>("odom_check_trans_thresh", 0.1);
    odom_check_rot_thresh = pnh.param<double>("odom_check_rot_thresh", 0.05);
    pairwise_check_trans_thresh = pnh.param<double>("pairwise_check_trans_thresh", 0.1);
    pairwise_check_rot_thresh = pnh.param<double>("pairwise_check_rot_thresh", 0.05);

    scManager.reset(new SCManager());
    inf_calclator.reset(new InformationMatrixCalculator(pnh));
    image_transport.reset(new image_transport::ImageTransport(pnh));
    pub_cur_sc = image_transport->advertise("/sc/cur",1);
    pub_pre_sc = image_transport->advertise("/sc/pre",1);

    scManager->setGridParams(sc_num_ring, sc_num_sector, sc_max_radius, sc_lidar_height);
    scManager->setScDistThresh(sc_dist_thresh);
    scManager->setAzimuthRange(sc_azimuth_range);

    double sc_occupancy_weight = pnh.param<double>("sc_occupancy_weight", 1000.0);
    scManager->setOccupancyWeight(sc_occupancy_weight);
}
 
LoopDetector::~LoopDetector() {}

double LoopDetector::computeMinLocalizabilityEigenvalue(const pcl::PointCloud<PointT>::ConstPtr& cloud) {
  if (!cloud || cloud->empty()) return 0.0;

  pcl::NormalEstimationOMP<PointT, pcl::Normal> ne;
  ne.setKSearch(localizability_k_neighbors_);
  ne.setInputCloud(cloud);

  pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>());
  ne.compute(*normals);

  Eigen::Matrix<double,6,6> Lambda = Eigen::Matrix<double,6,6>::Zero();
  size_t valid_count = 0;
  for (size_t i = 0; i < cloud->size(); ++i) {
    const auto& n = normals->at(i);
    if (!std::isfinite(n.normal_x) || !std::isfinite(n.normal_y) || !std::isfinite(n.normal_z))
      continue;
    const double n_norm_sq = n.normal_x*n.normal_x + n.normal_y*n.normal_y + n.normal_z*n.normal_z;
    if (n_norm_sq < 1e-6) continue;
    const Eigen::Vector3d n_vec(n.normal_x, n.normal_y, n.normal_z);
    const Eigen::Vector3d p(cloud->at(i).x, cloud->at(i).y, cloud->at(i).z);
    const Eigen::Vector3d lever = p.cross(n_vec);
    Eigen::Matrix<double,1,6> L_i;
    L_i << n_vec.transpose(), lever.transpose();
    Lambda += L_i.transpose() * L_i;
    ++valid_count;
  }

  if (valid_count < 6) return 0.0;
  const Eigen::Matrix<double,6,6> Lambda_norm = Lambda / static_cast<double>(valid_count);
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double,6,6>> es(Lambda_norm);
  return es.eigenvalues().minCoeff();
}

/**
 * @brief detect loops and add them to the pose graph
 * @param keyframes       keyframes
 * @param new_keyframes   newly registered keyframes
 * @param graph_slam      pose graph
 */
std::vector<Loop::Ptr> LoopDetector::detect(const std::vector<KeyFrame::Ptr>& keyframes, const std::deque<KeyFrame::Ptr>& new_keyframes, radar_graph_slam::GraphSLAM& graph_slam) {
    std::vector<Loop::Ptr> detected_loops;
    for(const auto& new_keyframe : new_keyframes) {
        const auto t_keyframe = rio::TimingLog::now();
        std::vector<KeyFrame::Ptr> candidates;
        Loop::Ptr loop = nullptr;
        if (enable_pf){
        const auto t_pf = rio::TimingLog::now();
        start_ms_pf = clock();
        candidates = find_candidates(keyframes, new_keyframe);
        end_ms_pf = clock();
        timing.record("candidates", t_pf, new_keyframe->stamp.toSec(), static_cast<long>(candidates.size()));
        }
        else{
        for (auto kf:keyframes){
            if (new_keyframe->accum_distance > kf->accum_distance + distance_thresh);
            candidates.push_back(kf);
        }
        }
        loop = performScanContextLoopClosure(keyframes, candidates, new_keyframe); // 找与new_keyframe匹配的SC
        // count: 1 if a loop was accepted
        timing.record("keyframe", t_keyframe, new_keyframe->stamp.toSec(), loop ? 1 : 0);
        // auto loop = matching(candidates, new_keyframe);
        if(loop) {
        detected_loops.push_back(loop);
        double time_used = double(end_ms_pf - start_ms_pf) / CLOCKS_PER_SEC;
        pf_time.push_back(time_used);
        time_used = double(end_ms_sc - start_ms_sc) / CLOCKS_PER_SEC;
        sc_time.push_back(time_used);
        time_used = double(end_ms_oc - start_ms_oc) / CLOCKS_PER_SEC;
        oc_time.push_back(time_used);
        }
    }

    return detected_loops;
}


/**
 * @brief find loop candidates. A detected loop begins at one of #keyframes and ends at #new_keyframe
 * @param keyframes      candidate keyframes of loop start
 * @param new_keyframe   loop end keyframe
 * @return loop candidates
 */
std::vector<KeyFrame::Ptr> LoopDetector::find_candidates(const std::vector<KeyFrame::Ptr>& keyframes, const KeyFrame::Ptr& new_keyframe) const {
    // 1. too close to the last registered loop edge
    double dist_btn_last_loop_edge = new_keyframe->accum_distance - last_loop_edge_accum_distance;
    if(dist_btn_last_loop_edge < min_loop_interval_dist) {
        return std::vector<KeyFrame::Ptr>();
    }
    // Pick loop candicates considering distance and barometer measurements
    std::vector<KeyFrame::Ptr> candidates;
    candidates.reserve(32);

    for(const auto& k : keyframes) {
        // 2. traveled distance between keyframes is too small
        double accum_distance = new_keyframe->accum_distance - k->accum_distance;
        if(accum_distance < accum_distance_thresh) {
        continue; 
        }
        // 3. If keyframes_ have similar barometer measurements // value
        if (k->altitude.is_initialized()){
        if(fabs(k->altitude.value()[0] - new_keyframe->altitude.value()[0]) > max_baro_difference)
            continue;
        }
        // 4. yaw angle difference
        const Eigen::Isometry3d new_est = keyframe_estimate(new_keyframe);
        const Eigen::Isometry3d cand_est = keyframe_estimate(k);
        Eigen::Matrix4d T = cand_est.matrix().inverse() * new_est.matrix();
        Eigen::Vector3d ypr_diff = R2ypr_(T.block<3,3>(0,0));
        if (abs(ypr_diff(0) * 180/M_PI) > max_yaw_difference)
            continue;
        // 5. estimated distance between new-keyframe is too Large
        Eigen::Vector3d pos_between = T.block<3,1>(0,3);
        double dist = pos_between.norm(); // measure x-y distance
        double x_diff = pos_between(0), y_diff = pos_between(1), z_diff = pos_between(2);
        double rad_xy_loop = loop_last_edge_radius_base_ + dist_btn_last_loop_edge * odom_drift_xy * drift_scale_xy;
        double rad_z_loop = loop_last_edge_radius_base_ + dist_btn_last_loop_edge * odom_drift_z * drift_scale_z;
        double aa_lle = pow((x_diff/rad_xy_loop),2) + pow((y_diff/rad_xy_loop),2);
        if (aa_lle > 1) continue;

        // Adaptive search radius: resets to base after each loop closure and
        // grows with odometry drift accumulated since that loop.  This keeps
        // the candidate search tight after a correction and lets it expand as
        // drift re-accumulates.
        //   rad_xy = base + drift_rate * dist_since_last_loop * scale
        double rad_xy = loop_candidate_radius_base_
                      + odom_drift_xy * dist_btn_last_loop_edge * drift_scale_xy;
        double rad_z = loop_candidate_radius_base_z_
                     + odom_drift_z * dist_btn_last_loop_edge * drift_scale_z;
        double aa = pow((x_diff/rad_xy),2)+pow((y_diff/rad_xy),2);//+pow((z_diff/rad_z),2);
        if(aa > 1)  // candidate keyframe pose is out of elipse  (dist > distance_thresh)
        continue;

        candidates.push_back(k);
    }

    return candidates;
}


Loop::Ptr LoopDetector::performScanContextLoopClosure(const std::vector<KeyFrame::Ptr>& keyframes, const std::vector<KeyFrame::Ptr>& candidate_keyframes, const KeyFrame::Ptr& new_keyframe)
{
    start_ms_sc = clock();
    if (candidate_keyframes.empty() == true){
        return nullptr;
        // ROS_INFO("\033[33m Cannot find Loop Candidate \033[0m");
    }
    std::cout << "\033[36m" << " New keyframe index: " << new_keyframe->index << ". " 
    << "Number of candidate frames: " << candidate_keyframes.size();
    // << "Candidate frames index: ";
    // for (auto& ckf : candidate_keyframes){
    //   std::cout << ckf->index << " ";
    // }
    std::cout << "\033[0m" << endl;

    // Detect keys, first: nn index, second: yaw diff
    const auto t_sc = rio::TimingLog::now();
    auto detectResult = scManager->detectLoopClosureID(candidate_keyframes, new_keyframe);
    timing.record("sc_search", t_sc, new_keyframe->stamp.toSec(), static_cast<long>(candidate_keyframes.size()));
    int loopKeyCur = new_keyframe->index;
    int loopKeyPre = detectResult.first;
    float yawDiffRad = detectResult.second; // not use for v1 (because pcl icp withi initial somthing wrong...)
    if( loopKeyPre == -1 )  return nullptr; /* No loop found */

    auto is_valid_old_keyframe_index = [&keyframes](int idx) {
        return idx >= 0 && static_cast<size_t>(idx) < keyframes.size();
    };
    if (!is_valid_old_keyframe_index(loopKeyPre)) {
        ROS_WARN("Loop closure candidate rejected: matched index %d is out of range (keyframes size=%zu).",
                 loopKeyPre, keyframes.size());
        return nullptr;
    }

    // extract cloud
    pcl::PointCloud<PointT>::Ptr cureKeyframeCloud(new pcl::PointCloud<PointT>());
    pcl::PointCloud<PointT>::Ptr prevKeyframeCloud(new pcl::PointCloud<PointT>());
    {
        // Guard against freed clouds: old keyframes have their point cloud
        // released by the graph-slam nodelet to save memory.  If the matched
        // keyframe's cloud has been freed, skip ICP and reject this candidate
        // gracefully instead of crashing with a null-pointer dereference.
        if (!new_keyframe->cloud || !keyframes[loopKeyPre]->cloud) {
            ROS_WARN("Loop closure candidate (cur=%d, pre=%d) rejected: cloud has been freed.",
                     loopKeyCur, loopKeyPre);
            return nullptr;
        }
        *cureKeyframeCloud += *new_keyframe->cloud; // Because new_keyframe is not in keyframes
        *prevKeyframeCloud += *keyframes[loopKeyPre]->cloud;
    }

    // --- Localizability gate (Idea 2b) ---
    // Run BEFORE ICP to avoid wasting alignment on degenerate candidate submaps.
    // Gate only on prevKeyframeCloud (the stored candidate); the query scan
    // is not gated so degenerate current scans can still benefit from
    // loop closures to well-conditioned stored keyframes.
    if (enable_localizability_gate_) {
      double lam_cand = computeMinLocalizabilityEigenvalue(prevKeyframeCloud);
      if (lam_cand < localizability_min_eigenvalue_) {
        std::cout << "\033[33m[LoopGate] Rejected: candidate min_eig=" << lam_cand
                  << " thresh=" << localizability_min_eigenvalue_ << "\033[0m\n";
        return nullptr;
      }
    }

    registration->setInputSource(cureKeyframeCloud);
    registration->setInputTarget(prevKeyframeCloud);
    pcl::PointCloud<PointT>::Ptr unused_result(new pcl::PointCloud<PointT>());
    // Registration from each configured start; the converged result with the
    // lower fitness score is kept. Identity fails when the two keyframes are
    // metres apart (it converges near identity), the graph start when the graph
    // has drifted by more than that offset (before the first loop of a revisit).
    bool converged = false;
    double fitness = std::numeric_limits<double>::max();
    Eigen::Matrix4f correctionLidarFrame = Eigen::Matrix4f::Identity();
    auto keep_if_better = [&](double* f_out) {
        if (!registration->hasConverged()) return false;
        const double f = registration->getFitnessScore();
        *f_out = f;
        if (converged && f >= fitness) return false;
        converged = true;
        fitness = f;
        correctionLidarFrame = registration->getFinalTransformation();
        return true;
    };
    double fitness_identity = -1.0, fitness_graph = -1.0;
    const auto t_reg = rio::TimingLog::now();
    if (guess_identity_) {
        registration->align(*unused_result);
        keep_if_better(&fitness_identity);
    }
    if (guess_graph_) {
        // Pose of the current keyframe in the matched one, from the graph. The
        // Scan Context yaw is not used: it is quantised to one sector and wraps
        // over the partial azimuth span.
        Eigen::Isometry3d cur_est = keyframe_estimate(new_keyframe);
        Eigen::Isometry3d pre_est = keyframe_estimate(keyframes[loopKeyPre]);
        cur_est.linear() = Eigen::Quaterniond(cur_est.linear()).normalized().toRotationMatrix();
        pre_est.linear() = Eigen::Quaterniond(pre_est.linear()).normalized().toRotationMatrix();
        const Eigen::Matrix4f guess = (pre_est.inverse() * cur_est).matrix().cast<float>();
        registration->align(*unused_result, guess);
        const bool kept = keep_if_better(&fitness_graph);
        std::cout << "[LoopGuess] " << loopKeyCur << " -> " << loopKeyPre << ": fitness identity " << fitness_identity
                  << ", graph " << fitness_graph << " (guess offset " << guess.block<3,1>(0,3).norm() << " m); kept "
                  << (kept ? "graph" : (converged ? "identity" : "none")) << std::endl;
    }
    end_ms_sc = clock();
    // count: alignments of this match (one per configured start)
    timing.record("registration", t_reg, new_keyframe->stamp.toSec(), int(guess_identity_) + int(guess_graph_));

    if (!converged || fitness > historyKeyframeFitnessScore) {
        std::cout << "\033[31m" << "ICP fitness test failed. ICP convergence: " << converged << " (" << (converged ? fitness : registration->getFitnessScore()) << " > " << historyKeyframeFitnessScore << "). Reject this SC loop." << "\033[0m" << std::endl;
        return nullptr;
    }

    Eigen::Isometry3d poseFrom(Eigen::Isometry3d::Identity());
    Eigen::Isometry3d poseTo(Eigen::Isometry3d::Identity());
    Eigen::Vector3d vec = Eigen::Vector3d(correctionLidarFrame(0,3),correctionLidarFrame(1,3),correctionLidarFrame(2,3));
    Eigen::Matrix3d mat = correctionLidarFrame.block<3,3>(0,0).cast<double>();
    poseFrom.prerotate(mat); // Set rotation
    poseFrom.pretranslate(vec);
    Eigen::Isometry3d T_lc_ij = poseFrom.inverse() * poseTo;
    
    /****** Incremental Consistent Measurement Set Maximization ******/
    // Odometry check (source_frame<->target_frame and source_frame<->last_loop_edge)
    start_ms_oc = clock();
    if (enable_odom_check){
        // source_frame <-> target_frame
        Eigen::Isometry3d T_odom_ji = new_keyframe->odom_scan2scan.inverse() * keyframes[loopKeyPre]->odom_scan2scan;
        Eigen::Isometry3d T_err_ij = T_lc_ij * T_odom_ji;
        int num_between = loopKeyCur - loopKeyPre;// the number of edges along the loop
        if (num_between <= 0) {
            ROS_WARN("Loop closure candidate rejected: invalid keyframe ordering (cur=%d, pre=%d).",
                     loopKeyCur, loopKeyPre);
            return nullptr;
        }
        Eigen::AngleAxisd rotation_vector;
        rotation_vector.fromRotationMatrix(T_err_ij.rotation());
        double oc_err_trans = T_err_ij.translation().norm() / num_between;
        double oc_err_rot = rotation_vector.angle() / num_between;
        // double err_rot = std::acos(Eigen::Quaterniond(T_err_ij.rotation()).w())/num_between;
        // cout << oc_err_rot << " " << err_rot << endl;
        if(oc_err_trans > odom_check_trans_thresh || oc_err_rot > odom_check_rot_thresh){
        cout << "\033[31m Odometry Check invalid, Translation Error: " << oc_err_trans 
                << ", rotation Error: " << oc_err_rot << " \033[0m" << endl;
        return nullptr;
        }
        // source_frame <-> last_loop_edge

    }
    end_ms_oc = clock();
    
    if (!loopIndexQueue.empty()){
        for (size_t i = loopIndexQueue.size()-1; i < loopIndexQueue.size(); i++) {
            const int hist_from = loopIndexQueue.at(i).first;
            const int hist_to = loopIndexQueue.at(i).second;
            if (!is_valid_old_keyframe_index(hist_from) || !is_valid_old_keyframe_index(hist_to)) {
                ROS_WARN("Skipping pairwise loop check: historical loop edge index out of range "
                         "(from=%d, to=%d, keyframes size=%zu).",
                         hist_from, hist_to, keyframes.size());
                continue;
            }
            // Pairwise Consistency check
#if 0
            // Eigen::Isometry3d T_odom_jl = Eigen::Isometry3d( keyframes[loopIndexQueue.at(i).second]->node->estimate().matrix().inverse() * new_keyframe->node->estimate().matrix());
            Eigen::Isometry3d T_odom_jl = keyframes[loopIndexQueue.at(i).second]->odom_scan2scan.inverse() * new_keyframe->odom_scan2scan;
            Eigen::Isometry3d T_lc_lk = loopPoseQueue.at(i);
            // Eigen::Isometry3d T_odom_ki = Eigen::Isometry3d( keyframes[loopKeyPre]->node->estimate().matrix().inverse() * keyframes[loopIndexQueue.at(i).first]->node->estimate().matrix());
            Eigen::Isometry3d T_odom_ki = keyframes[loopKeyPre]->odom_scan2scan.inverse() * keyframes[loopIndexQueue.at(i).first]->odom_scan2scan;
            Eigen::Isometry3d T_err_ij_kl = T_lc_ij * T_odom_jl * T_lc_lk * T_odom_ki;
#endif
            Eigen::Isometry3d T_odom_li = keyframes[loopKeyPre]->odom_scan2scan.inverse() * keyframes[hist_to]->odom_scan2scan;
            Eigen::Isometry3d T_lc_kl = loopPoseQueue.at(i).inverse();
            Eigen::Isometry3d T_odom_jk = keyframes[hist_from]->odom_scan2scan.inverse() * new_keyframe->odom_scan2scan;
            Eigen::Isometry3d T_err_ij_kl = T_lc_ij * T_odom_li * T_lc_kl * T_odom_jk;

            Eigen::AngleAxisd rotation_vector;
            rotation_vector.fromRotationMatrix(T_err_ij_kl.rotation());
            // int num_between = loopKeyCur - loopKeyPre - (loopIndexQueue.at(i).first - loopIndexQueue.at(i).second);
            double pcc_err_trans = T_err_ij_kl.translation().norm();
            cout << "T_err_ij_kl translation: " << T_err_ij_kl.translation().norm() << endl;
            double pcc_err_rot = rotation_vector.angle();
            if(pcc_err_trans > pairwise_check_trans_thresh || pcc_err_rot > pairwise_check_rot_thresh){
            ROS_INFO("\033[31m Pairwise check invalid, Translation Error: %lf, rotation Error: %lf \033[0m", pcc_err_trans, pcc_err_rot);
            return nullptr;
            }
        }
    }
    
    std::cout << "\033[32m" << " Add this ScanContext loop. ICP fitness test passed ( Fitness Score " << fitness << " < " << historyKeyframeFitnessScore << "). " << "\033[0m" << std::endl;

    // Publish context as image
    Eigen::MatrixXd& cur_sc = scManager->polarcontexts_.at(loopKeyCur);
    Eigen::MatrixXd& pre_sc = scManager->polarcontexts_.at(loopKeyPre);
    cv::Mat mat_cur_sc = makeSCImage(cur_sc);
    cv::Mat color_cur_sc = getColorImage(mat_cur_sc);
    cv::Mat mat_pre_sc = makeSCImage(pre_sc);
    cv::Mat color_pre_sc = getColorImage(mat_pre_sc);

    sensor_msgs::ImagePtr cur_img_msg=cv_bridge::CvImage(std_msgs::Header(),"bgr8",color_cur_sc).toImageMsg();
    pub_cur_sc.publish(cur_img_msg);
    sensor_msgs::ImagePtr pre_img_msg=cv_bridge::CvImage(std_msgs::Header(),"bgr8",color_pre_sc).toImageMsg();
    pub_pre_sc.publish(pre_img_msg);

    // robust kernel for a SC loop
    Eigen::MatrixXd information = inf_calclator->calc_information_matrix(cureKeyframeCloud, prevKeyframeCloud, T_lc_ij);

    if(new_keyframe->accum_distance > last_loop_edge_accum_distance){
        last_loop_edge_accum_distance = new_keyframe->accum_distance;
        last_loop_edge_index = new_keyframe->index;
    }

    // Add pose constraint
    mtx.lock();
    loopIndexQueue.push_back(make_pair(loopKeyCur, loopKeyPre));
    loopPoseQueue.push_back(T_lc_ij);
    loopInfoQueue.push_back(information);
    mtx.unlock();
    // Add loop constriant
    loopIndexContainer.insert(std::pair<int, int>(loopKeyCur, loopKeyPre)); // giseop for multimap

    return std::make_shared<Loop>(new_keyframe, keyframes[loopKeyPre], T_lc_ij.matrix().cast<float>());
}

cv::Mat LoopDetector::makeSCImage(Eigen::MatrixXd src_mat)
{
    // double max_ = src_mat.rowwise().maxCoeff().colwise().maxCoeff().value();
    // double min_ = src_mat.rowwise().minCoeff().colwise().minCoeff().value();
    double max_ = 35;
    double min_ = 0;
    cv::Mat ssc = cv::Mat::zeros(cv::Size(scManager->PC_NUM_SECTOR, scManager->PC_NUM_RING), CV_8U);
    for (int i = 0; i < scManager->PC_NUM_SECTOR; i++) { // 60
        for (int j = 0; j < scManager->PC_NUM_RING; j++) { // 20
            double& d = src_mat(j,i);
            int uc = round((d - min_) / (max_ - min_) * 255);
            ssc.at<uchar>(j, i) = uc;
        }
    }
    return ssc;
}

cv::Mat LoopDetector::getColorImage(cv::Mat &desc)
{
    cv::Mat out = cv::Mat::zeros(desc.size(), CV_8UC3);
    for (int i = 0; i < desc.rows; ++i)
    {
        for (int j = 0; j < desc.cols; ++j)
        {
            int value_mono = (int)desc.at<uchar>(i, j);//std::get<2>(_argmax_to_rgb[(int)desc.at<uchar>(i, j)]);
            if (value_mono == 0){
                out.at<cv::Vec3b>(i, j)[0] = 255;
                out.at<cv::Vec3b>(i, j)[1] = 255;
                out.at<cv::Vec3b>(i, j)[2] = 255;
            } else {
                Eigen::Vector3d bgr = monoToRainbow(value_mono);
                out.at<cv::Vec3b>(i, j)[0] = (int)bgr(0);//255 - value_mono;
                out.at<cv::Vec3b>(i, j)[1] = (int)bgr(1);//0;//std::min(std::max(128 - value_mono, 0), value_mono);
                out.at<cv::Vec3b>(i, j)[2] = (int)bgr(2);//value_mono;
            }
        }
    }
    return out;
}


Eigen::Isometry3d LoopDetector::keyframe_estimate(const KeyFrame::Ptr& keyframe) const {
    return pose_lookup_fn_ ? pose_lookup_fn_(keyframe->index) : keyframe->node->estimate();
}

double LoopDetector::get_distance_thresh() const {
    return distance_thresh;
}

double LoopDetector::get_loop_candidate_radius_base() const {
    return loop_candidate_radius_base_;
}

double LoopDetector::get_loop_last_edge_radius_base() const {
    return loop_last_edge_radius_base_;
}

double LoopDetector::get_last_loop_edge_accum_distance() const {
    return last_loop_edge_accum_distance;
}

double LoopDetector::compute_loop_candidate_radius(double accum_distance) const {
    return loop_candidate_radius_base_ + odom_drift_xy * accum_distance * drift_scale_xy;
}

#if 0
/**
 * @brief To validate a loop candidate this function applies a scan matching between keyframes consisting the loop. If they are matched well, the loop is added to the pose graph
 * @param candidate_keyframes  candidate keyframes of loop start
 * @param new_keyframe         loop end keyframe
 * @param graph_slam           graph slam
 */
Loop::Ptr LoopDetector::matching(const std::vector<KeyFrame::Ptr>& candidate_keyframes, const KeyFrame::Ptr& new_keyframe) {
    if(candidate_keyframes.empty()) {
        return nullptr;
    }

    registration->setInputTarget(new_keyframe->cloud);

    double best_score = std::numeric_limits<double>::max();
    KeyFrame::Ptr best_matched;
    Eigen::Matrix4f relative_pose;

    std::cout << std::endl;
    std::cout << "--- loop detection ---" << std::endl;
    std::cout << "num_candidates: " << candidate_keyframes.size() << std::endl;
    std::cout << "matching" << std::flush;
    auto t1 = ros::Time::now();

    pcl::PointCloud<PointT>::Ptr aligned(new pcl::PointCloud<PointT>());
    for(const auto& candidate : candidate_keyframes) {
        registration->setInputSource(candidate->cloud);
        Eigen::Isometry3d new_keyframe_estimate = new_keyframe->node->estimate();
        new_keyframe_estimate.linear() = Eigen::Quaterniond(new_keyframe_estimate.linear()).normalized().toRotationMatrix();
        Eigen::Isometry3d candidate_estimate = candidate->node->estimate();
        candidate_estimate.linear() = Eigen::Quaterniond(candidate_estimate.linear()).normalized().toRotationMatrix();
        Eigen::Matrix4f guess = (new_keyframe_estimate.inverse() * candidate_estimate).matrix().cast<float>();
        guess(2, 3) = 0.0;
        registration->align(*aligned, guess);
        std::cout << "." << std::flush;

        double score = registration->getFitnessScore(fitness_score_max_range);
        if(!registration->hasConverged() || score > best_score) {
        continue;
        }

        best_score = score;
        best_matched = candidate;
        relative_pose = registration->getFinalTransformation();
    }

    auto t2 = ros::Time::now();
    std::cout << " done" << std::endl;
    std::cout << "best_score: " << boost::format("%.3f") % best_score << "    time: " << boost::format("%.3f") % (t2 - t1).toSec() << "[sec]" << std::endl;

    if(best_score > fitness_score_thresh) {
        std::cout << "loop not found..." << std::endl;
        return nullptr;
    }

    std::cout << "loop found!!" << std::endl;
    std::cout << "relative pose: " << relative_pose.block<3, 1>(0, 3) << " - " << Eigen::Quaternionf(relative_pose.block<3, 3>(0, 0)).coeffs().transpose() << std::endl;

    last_loop_edge_accum_distance = new_keyframe->accum_distance;

    return std::make_shared<Loop>(new_keyframe, best_matched, relative_pose);
}
#endif


}  // namespace radar_graph_slam
