/* 
Developer: Chunran Zheng <zhengcr@connect.hku.hk>

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#ifndef QR_DETECT_HPP
#define QR_DETECT_HPP
#include <cv_bridge/cv_bridge.h>
#include <image_geometry/pinhole_camera_model.h>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <ros/ros.h>
#include <opencv2/aruco.hpp>
#include <ceres/ceres.h>
#include <ceres/rotation.h>
#include "common_lib.h"

// Ceres cost: TS pixel reprojection error of one board corner under a 6-DoF pose
// (rt[0..2] angle-axis, rt[3..5] translation). Intrinsics are fixed constants.
struct TSBoardPoseCost
{
  TSBoardPoseCost(const cv::Point2d &obs, const cv::Point3d &Pw,
                  double fx, double fy, double cx, double cy,
                  double xi, double lamda, double alpha, double b, double c)
      : obs_(obs), Pw_(Pw), fx_(fx), fy_(fy), cx_(cx), cy_(cy),
        xi_(xi), lamda_(lamda), alpha_(alpha), b_(b), c_(c) {}

  template <typename T>
  bool operator()(const T *const rt, T *residuals) const
  {
    T p[3] = {T(Pw_.x), T(Pw_.y), T(Pw_.z)};
    T P[3];
    ceres::AngleAxisRotatePoint(rt, p, P);
    P[0] += rt[3]; P[1] += rt[4]; P[2] += rt[5];

    T d1 = ceres::sqrt(P[0] * P[0] + P[1] * P[1] + P[2] * P[2]);
    T t2 = P[2] + T(xi_) * d1;
    T d2 = ceres::sqrt(P[0] * P[0] + P[1] * P[1] + t2 * t2);
    T t3 = P[2] + T(xi_) * d1 + T(lamda_) * d2;
    T d3 = ceres::sqrt(P[0] * P[0] + P[1] * P[1] + t3 * t3);
    T ksai = P[2] + T(xi_) * d1 + T(lamda_) * d2 + T(alpha_ / (1.0 - alpha_)) * d3;

    residuals[0] = (T(fx_) * P[0] / ksai + T(b_) * P[1] / ksai + T(cx_)) - T(obs_.x);
    residuals[1] = (T(c_) * P[0] / ksai + T(fy_) * P[1] / ksai + T(cy_)) - T(obs_.y);
    return true;
  }

  static ceres::CostFunction *Create(const cv::Point2d &obs, const cv::Point3d &Pw,
      double fx, double fy, double cx, double cy,
      double xi, double lamda, double alpha, double b, double c)
  {
    return new ceres::AutoDiffCostFunction<TSBoardPoseCost, 2, 6>(
        new TSBoardPoseCost(obs, Pw, fx, fy, cx, cy, xi, lamda, alpha, b, c));
  }

  cv::Point2d obs_;
  cv::Point3d Pw_;
  double fx_, fy_, cx_, cy_, xi_, lamda_, alpha_, b_, c_;
};

class QRDetect
{
  private:
    double marker_size_, delta_width_qr_center_, delta_height_qr_center_;
    double delta_width_circles_, delta_height_circles_;
    int min_detected_markers_;
    cv::Ptr<cv::aruco::Dictionary> dictionary_;
  
  public:
    ros::Publisher qr_pub_;
    cv::Mat imageCopy_;
    TripleSphereCamera ts_;

    QRDetect(ros::NodeHandle &nh, Params& params) 
    {
      marker_size_ = params.marker_size;
      delta_width_qr_center_ = params.delta_width_qr_center;
      delta_height_qr_center_ = params.delta_height_qr_center;
      delta_width_circles_ = params.delta_width_circles;
      delta_height_circles_ = params.delta_height_circles;
      min_detected_markers_ = params.min_detected_markers;
      
      // Initialize Triple-Sphere fisheye camera model
      ts_ = TripleSphereCamera(params.fx, params.fy, params.cx, params.cy,
                               params.xi, params.lamda, params.alpha, params.b, params.c);

      // Initialize QR dictionary
      dictionary_ = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_6X6_250);

      qr_pub_ = nh.advertise<sensor_msgs::PointCloud2>("qr_cloud", 1);
    }

    cv::Point2f projectPointDist(cv::Point3f pt_cv)
    {
      // Project a 3D point (camera frame) to pixel using the TS fisheye model
      cv::Mat P = (cv::Mat_<double>(3, 1) << pt_cv.x, pt_cv.y, pt_cv.z);
      cv::Point2d uv = ts_.project(P);
      return cv::Point2f((float)uv.x, (float)uv.y);
    }

    void comb(int N, int K, std::vector<std::vector<int>> &groups) {
      int upper_factorial = 1;
      int lower_factorial = 1;

      for (int i = 0; i < K; i++) {
        upper_factorial *= (N - i);
        lower_factorial *= (K - i);
      }
      int n_permutations = upper_factorial / lower_factorial;

      if (DEBUG)
        cout << N << " centers found. Iterating over " << n_permutations
            << " possible sets of candidates" << endl;

      std::string bitmask(K, 1);  // K leading 1's
      bitmask.resize(N, 0);       // N-K trailing 0's

      // print integers and permute bitmask
      do {
        std::vector<int> group;
        for (int i = 0; i < N; ++i)  // [0..N-1] integers
        {
          if (bitmask[i]) {
            group.push_back(i);
          }
        }
        groups.push_back(group);
      } while (std::prev_permutation(bitmask.begin(), bitmask.end()));

      assert(groups.size() == n_permutations);
    }

    void detect_qr(cv::Mat &image, pcl::PointCloud<pcl::PointXYZ>::Ptr centers_cloud) 
    {      
      image.copyTo(imageCopy_);

      // Create vector of markers corners. 4 markers * 4 corners
      // Markers order:
      // 0-------1
      // |       |
      // |   C   |
      // |       |
      // 3-------2

      // WARNING: IDs are in different order:
      // Marker 0 -> aRuCo ID: 1
      // Marker 1 -> aRuCo ID: 2
      // Marker 2 -> aRuCo ID: 4
      // Marker 3 -> aRuCo ID: 3

      std::vector<std::vector<cv::Point3f>> boardCorners;
      std::vector<cv::Point3f> boardCircleCenters;
      float width = delta_width_qr_center_;
      float height = delta_height_qr_center_;
      float circle_width = delta_width_circles_ / 2.;
      float circle_height = delta_height_circles_ / 2.;
      boardCorners.resize(4);
      for (int i = 0; i < 4; ++i) {
        int x_qr_center =
            (i % 3) == 0 ? -1 : 1;  // x distances are substracted for QRs on the
                                    // left, added otherwise
        int y_qr_center =
            (i < 2) ? 1 : -1;  // y distances are added for QRs above target's
                              // center, substracted otherwise
        float x_center = x_qr_center * width;
        float y_center = y_qr_center * height;

        cv::Point3f circleCenter3d(x_qr_center * circle_width,
                                  y_qr_center * circle_height, 0);
        boardCircleCenters.push_back(circleCenter3d);
        for (int j = 0; j < 4; ++j) {
          int x_qr = (j % 3) == 0 ? -1 : 1;  // x distances are added for QRs 0 and
                                            // 3, substracted otherwise
          int y_qr = (j < 2) ? 1 : -1;  // y distances are added for QRs 0 and 1,
                                        // substracted otherwise
          cv::Point3f pt3d(x_center + x_qr * marker_size_ / 2.,
                          y_center + y_qr * marker_size_ / 2., 0);
          boardCorners[i].push_back(pt3d);
        }
      }

      std::vector<int> boardIds{1, 2, 4, 3};  // IDs order as explained above

      cv::Ptr<cv::aruco::DetectorParameters> parameters =
          cv::aruco::DetectorParameters::create();
      // set tp use corner refinement for accuracy, values obtained
      // for pixel coordinates are more accurate than the neaterst pixel

    #if (CV_MAJOR_VERSION == 3 && CV_MINOR_VERSION <= 2) || CV_MAJOR_VERSION < 3
      parameters->doCornerRefinement = true;
    #else
      parameters->cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
    #endif

      // Detect markers
      std::vector<int> ids;
      std::vector<std::vector<cv::Point2f>> corners;
      cv::aruco::detectMarkers(image, dictionary_, corners, ids, parameters);

      // Draw detections if at least one marker detected
      if (ids.size() > 0) cv::aruco::drawDetectedMarkers(imageCopy_, corners, ids);

      // ids.size(): 4
      if (ids.size() >= min_detected_markers_ && ids.size() <= TARGET_NUM_CIRCLES)
      {
        pcl::PointCloud<pcl::PointXYZ>::Ptr candidates_cloud(new pcl::PointCloud<pcl::PointXYZ>);

        // --- Estimate board pose under the TS fisheye model ---
        // Gather 3D-2D correspondences: board corner (target frame) -> detected pixel.
        std::vector<cv::Point3d> obj_pts;
        std::vector<cv::Point2d> img_px;
        for (size_t m = 0; m < ids.size(); ++m)
        {
          int idx = -1;
          for (int bi = 0; bi < 4; ++bi)
            if (boardIds[bi] == ids[m]) idx = bi;
          if (idx < 0) continue;
          for (int cc = 0; cc < 4; ++cc)
          {
            obj_pts.emplace_back(boardCorners[idx][cc].x, boardCorners[idx][cc].y, boardCorners[idx][cc].z);
            img_px.emplace_back(corners[m][cc].x, corners[m][cc].y);
          }
        }
        if (obj_pts.size() < 4)
        {
          ROS_WARN("[Mono] Not enough marker correspondences for TS pose. Skipping frame...");
          return;
        }

        // Recenter the bearing so the target faces forward before normalizing,
        // keeping large incidence angles on the wide-FoV fisheye well-conditioned.
        cv::Point3d pc = ts_.get_unit_sphere_coordinate(img_px[img_px.size() / 2]);
        double a_yaw = std::atan2(pc.x, pc.z);
        double a_pit = std::asin(std::max(-1.0, std::min(1.0, pc.y)));
        cv::Mat R1 = (cv::Mat_<double>(3, 3) << cos(a_yaw), 0, -sin(a_yaw),
                                                0,          1,  0,
                                                sin(a_yaw), 0,  cos(a_yaw));
        cv::Mat R2 = (cv::Mat_<double>(3, 3) << 1, 0,          0,
                                                0, cos(a_pit), -sin(a_pit),
                                                0, sin(a_pit),  cos(a_pit));
        cv::Mat transform = R2 * R1;

        std::vector<cv::Point2d> norm_px;
        norm_px.reserve(img_px.size());
        for (const auto &px : img_px)
        {
          cv::Point3d p = ts_.get_unit_sphere_coordinate(px, transform);
          norm_px.emplace_back(p.x / p.z, p.y / p.z);
        }

        // Solve pose on the recentered normalized rays (identity intrinsics, no distortion).
        cv::Mat rvec_pnp, tvec_pnp, R_pnp;
        cv::solvePnP(obj_pts, norm_px, cv::Mat::eye(3, 3, CV_64F), cv::Mat(),
                     rvec_pnp, tvec_pnp, false, cv::SOLVEPNP_ITERATIVE);
        cv::Rodrigues(rvec_pnp, R_pnp);

        // Undo the recenter rotation to bring the pose back to the true camera frame.
        R_pnp = transform.t() * R_pnp;
        tvec_pnp = transform.t() * tvec_pnp;

        // Refine the pose by minimizing the true TS pixel reprojection error
        // (intrinsics fixed; only the 6-DoF board pose is optimized). solvePnP
        // above minimized error on the normalized plane, which is non-linearly
        // mismatched to pixel error on a wide-FoV fisheye.
        {
          cv::Mat rvec_ref;
          cv::Rodrigues(R_pnp, rvec_ref);
          double rt[6] = {rvec_ref.at<double>(0), rvec_ref.at<double>(1), rvec_ref.at<double>(2),
                          tvec_pnp.at<double>(0), tvec_pnp.at<double>(1), tvec_pnp.at<double>(2)};
          ceres::Problem problem;
          for (size_t i = 0; i < obj_pts.size(); ++i)
          {
            problem.AddResidualBlock(
                TSBoardPoseCost::Create(img_px[i], obj_pts[i],
                                        ts_.fx(), ts_.fy(), ts_.cx(), ts_.cy(),
                                        ts_.xi(), ts_.lamda(), ts_.alpha(), ts_.b(), ts_.c()),
                new ceres::CauchyLoss(1.0), rt);
          }
          ceres::Solver::Options options;
          options.linear_solver_type = ceres::DENSE_QR;
          options.max_num_iterations = 100;
          options.minimizer_progress_to_stdout = false;
          ceres::Solver::Summary summary;
          ceres::Solve(options, &problem, &summary);

          cv::Mat rvec_out = (cv::Mat_<double>(3, 1) << rt[0], rt[1], rt[2]);
          cv::Rodrigues(rvec_out, R_pnp);
          tvec_pnp = (cv::Mat_<double>(3, 1) << rt[3], rt[4], rt[5]);
        }

        // Build transformation matrix to calibration target axis
        cv::Mat R;
        R_pnp.convertTo(R, CV_32F);
        cv::Mat t = cv::Mat::zeros(3, 1, CV_32F);
        t.at<float>(0) = (float)tvec_pnp.at<double>(0);
        t.at<float>(1) = (float)tvec_pnp.at<double>(1);
        t.at<float>(2) = (float)tvec_pnp.at<double>(2);

        cv::Mat board_transform = cv::Mat::eye(3, 4, CV_32F);
        R.copyTo(board_transform.rowRange(0, 3).colRange(0, 3));
        t.copyTo(board_transform.rowRange(0, 3).col(3));

        // Compute coordintates of circle centers
        for (int i = 0; i < boardCircleCenters.size(); ++i) {
          cv::Mat mat = cv::Mat::zeros(4, 1, CV_32F);
          mat.at<float>(0, 0) = boardCircleCenters[i].x;
          mat.at<float>(1, 0) = boardCircleCenters[i].y;
          mat.at<float>(2, 0) = boardCircleCenters[i].z;
          mat.at<float>(3, 0) = 1.0;

          // Transform center to target coords
          cv::Mat mat_qr = board_transform * mat;
          cv::Point3f center3d;
          center3d.x = mat_qr.at<float>(0, 0);
          center3d.y = mat_qr.at<float>(1, 0);
          center3d.z = mat_qr.at<float>(2, 0);

          // Draw center (DEBUG)
          cv::Point2f uv;
          uv = projectPointDist(center3d);
          circle(imageCopy_, uv, 5, Scalar(0, 255, 0), -1);

          // Add center to list
          pcl::PointXYZ qr_center;
          qr_center.x = center3d.x;
          qr_center.y = center3d.y;
          qr_center.z = center3d.z;
          candidates_cloud->push_back(qr_center);
        }

        /**
          NOTE: This is included here in the same way as the rest of the modalities
        to avoid obvious misdetections, which sometimes happened in our experiments.
        In this modality, it should be impossible to have more than a set of
        candidates, but we keep the ability of handling different combinations for
        eventual future extensions.

          Geometric consistency check
          At this point, circles' center candidates have been computed
        (found_centers). Now we need to select the set of 4 candidates that best fit
        the calibration target geometry. To that end, the following steps are
        followed: 1) Create a cloud with 4 points representing the exact geometry of
        the calibration target 2) For each possible set of 4 points: compute
        similarity score 3) Rotate back the candidates with the highest score to
        their original position in the cloud, and add them to cumulative cloud
        **/
        std::vector<std::vector<int>> groups;
        comb(candidates_cloud->size(), TARGET_NUM_CIRCLES, groups);
        double groups_scores[groups.size()];  // -1: invalid; 0-1 normalized score
        // groups.size() 1

        for (int i = 0; i < groups.size(); ++i) 
        {
          std::vector<pcl::PointXYZ> candidates;
          // Build candidates set
          for (int j = 0; j < groups[i].size(); ++j) {
            pcl::PointXYZ center;
            center.x = candidates_cloud->at(groups[i][j]).x;
            center.y = candidates_cloud->at(groups[i][j]).y;
            center.z = candidates_cloud->at(groups[i][j]).z;
            candidates.push_back(center);
          }

          // Compute candidates score
          Square square_candidate(candidates, delta_width_circles_,
                                  delta_height_circles_);
          groups_scores[i] = square_candidate.is_valid()
                                ? 1.0
                                : -1;  // -1 when it's not valid, 1 otherwise
        }

        int best_candidate_idx = -1;
        double best_candidate_score = -1;
        for (int i = 0; i < groups.size(); ++i) 
        {
          if (best_candidate_score == 1 && groups_scores[i] == 1) {
            // Exit 4: Several candidates fit target's geometry
            ROS_ERROR(
                "[Mono] More than one set of candidates fit target's geometry. "
                "Please, make sure your parameters are well set. Exiting callback");
            return;
          }
          if (groups_scores[i] > best_candidate_score) {
            best_candidate_score = groups_scores[i];
            best_candidate_idx = i;
          }
        }

        if (best_candidate_idx == -1) 
        {
          // Exit: No candidates fit target's geometry
          ROS_WARN(
              "[Mono] Unable to find a candidate set that matches target's "
              "geometry");
          return;
        }

        for (int j = 0; j < groups[best_candidate_idx].size(); ++j) 
        {
          centers_cloud->push_back(candidates_cloud->at(groups[best_candidate_idx][j]));
        }

        if (DEBUG) 
        {  // Draw centers
          for (int i = 0; i < centers_cloud->size(); i++) {
            cv::Point3f pt_circle1(centers_cloud->at(i).x, centers_cloud->at(i).y,centers_cloud->at(i).z);
            cv::Point2f uv_circle1;
            uv_circle1 = projectPointDist(pt_circle1);
            circle(imageCopy_, uv_circle1, 2, Scalar(255, 0, 255), -1);
          }
        }

        // Publish pointcloud messages
      } 
      else 
      {
        // Markers found != TARGET_NUM_CIRCLES
        ROS_WARN("%lu marker(s) found, %d expected. Skipping frame...", ids.size(),
                TARGET_NUM_CIRCLES);
      }
    }
};
typedef std::shared_ptr<QRDetect> QRDetectPtr;

#endif