#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include "ball_detector/msg/ball.hpp"

#include <opencv2/opencv.hpp>
#include <iostream>
#include <vector>

using namespace std;

int main(int argc, char** argv) {
    bool debug_mode = false;

    for (int i = 1; i < argc; i++) {
        if (std::string(argv[i]) == "--debug") {
            debug_mode = true;
        }
    }

    rclcpp::init(argc, argv);
    rclcpp::Logger logger_ = rclcpp::get_logger("ball_detector");
    RCLCPP_INFO(logger_, "Ball detector node started.");
    auto node = rclcpp::Node::make_shared("ball_publisher");
    auto pub = node->create_publisher<ball_detector::msg::Ball>("/ball_position", 10);
    RCLCPP_INFO(logger_, "Publisher created.");

    // === カメラパラメータ読み込み ===

    cv::FileStorage fs("/home/crs3/camera_ws/camera_ws/fry_ws/src/ball_detector/camera_calib.yml", cv::FileStorage::READ);
    //後で変えてね

    if (!fs.isOpened()) {
        RCLCPP_ERROR(logger_, "Failed to open camera calibration file!");
        return 0;
    }
    RCLCPP_INFO(logger_, "yml file loaded.");

    cv::Mat cameraMatrix, distCoeffs;
    fs["camera_matrix"] >> cameraMatrix;
    fs["distortion_coefficients"] >> distCoeffs;
    fs.release();
    RCLCPP_INFO(logger_, "Camera parameters loaded.");

    cameraMatrix.convertTo(cameraMatrix, CV_64F);
    distCoeffs.convertTo(distCoeffs, CV_64F);

    RCLCPP_INFO(logger_, "cameraMatrix size: %dx%d", cameraMatrix.rows, cameraMatrix.cols);

    double fx = cameraMatrix.at<double>(0, 0);
    double fy = cameraMatrix.at<double>(1, 1);
    double cx = cameraMatrix.at<double>(0, 2);
    double cy = cameraMatrix.at<double>(1, 2);
    RCLCPP_INFO(logger_, "Camera fx=%.2f, fy=%.2f", fx, fy);

    // === カメラ設定 ===

    cv::VideoCapture cap("/dev/video0", cv::CAP_V4L2);

    if (!cap.isOpened()) {
        RCLCPP_ERROR(logger_, "Failed to open video stream!");
        return 0;
    }   
    cap.set(cv::CAP_PROP_FRAME_WIDTH, 640);
    cap.set(cv::CAP_PROP_FRAME_HEIGHT, 480);
    cap.set(cv::CAP_PROP_FPS, 30);

    // === 歪み補正 ===
    cv::Mat map1, map2;
    cv::initUndistortRectifyMap(cameraMatrix, distCoeffs, cv::Mat(),
                                cameraMatrix, cv::Size(640, 480), CV_16SC2, map1, map2);

    RCLCPP_INFO(logger_, "Camera initialized.");


    // === パラメータ ===
    constexpr double ball_radius_m = 0.095;  // ボールの半径[m]（後で変えてね）

    cv::Mat frame, und, hsv, mask;

    RCLCPP_INFO(logger_, "Starting main loop.");

    while (rclcpp::ok()) {
        cap >> frame;
        if (frame.empty()) break;

        cv::remap(frame, und, map1, map2, cv::INTER_LINEAR);
        // === HSV変換 ===
        cv::cvtColor(und, hsv, cv::COLOR_BGR2HSV);

        static bool trackbar_initialized = false;
        static int h_low_r = 0, h_high_r = 17, s_low_r = 80, s_high_r = 255, v_low_r = 80, v_high_r = 255;
        static int h_low_r2 = 160, h_high_r2 = 179; // 赤の2つ目領域
        static int h_low_b = 85, h_high_b = 145, s_low_b = 80, s_high_b = 255, v_low_b = 80, v_high_b = 255;
        static int h_low_y = 17, h_high_y = 35, s_low_y = 80, s_high_y = 255, v_low_y = 80, v_high_y = 255;

        if(debug_mode){
            if (!trackbar_initialized) {
                cv::namedWindow("mask_r", cv::WINDOW_NORMAL);
                cv::resizeWindow("mask_r", 480, 360);
                cv::namedWindow("mask_b", cv::WINDOW_NORMAL);
                cv::resizeWindow("mask_b", 480, 360);
                cv::namedWindow("mask_y", cv::WINDOW_NORMAL);
                cv::resizeWindow("mask_y", 480, 360);
    
                // 赤1
                cv::createTrackbar("R1_H_low", "mask_r", &h_low_r, 179);
                cv::createTrackbar("R1_H_high", "mask_r", &h_high_r, 179);
                cv::createTrackbar("R_S_low", "mask_r", &s_low_r, 255);
                cv::createTrackbar("R_S_high", "mask_r", &s_high_r, 255);
                cv::createTrackbar("R_V_low", "mask_r", &v_low_r, 255);
                cv::createTrackbar("R_V_high", "mask_r", &v_high_r, 255);
    
                // 赤2
                cv::createTrackbar("R2_H_low", "mask_r", &h_low_r2, 179);
                cv::createTrackbar("R2_H_high", "mask_r", &h_high_r2, 179);
    
                // 青
                cv::createTrackbar("B_H_low", "mask_b", &h_low_b, 179);
                cv::createTrackbar("B_H_high", "mask_b", &h_high_b, 179);
                cv::createTrackbar("B_S_low", "mask_b", &s_low_b, 255);
                cv::createTrackbar("B_S_high", "mask_b", &s_high_b, 255);
                cv::createTrackbar("B_V_low", "mask_b", &v_low_b, 255);
                cv::createTrackbar("B_V_high", "mask_b", &v_high_b, 255);
    
                // 黄
                cv::createTrackbar("Y_H_low", "mask_y", &h_low_y, 179);
                cv::createTrackbar("Y_H_high", "mask_y", &h_high_y, 179);
                cv::createTrackbar("Y_S_low", "mask_y", &s_low_y, 255);
                cv::createTrackbar("Y_S_high", "mask_y", &s_high_y, 255);
                cv::createTrackbar("Y_V_low", "mask_y", &v_low_y, 255);
                cv::createTrackbar("Y_V_high", "mask_y", &v_high_y, 255);
    
                trackbar_initialized = true;
            }
        }
        

        // --- HSV範囲に基づくマスク作成 ---
        cv::Mat mask_r1, mask_r2, mask_r, mask_b, mask_y;

        cv::inRange(hsv, cv::Scalar(h_low_r, s_low_r, v_low_r), cv::Scalar(h_high_r, s_high_r, v_high_r), mask_r1);
        cv::inRange(hsv, cv::Scalar(h_low_r2, s_low_r, v_low_r), cv::Scalar(h_high_r2, s_high_r, v_high_r), mask_r2);
        cv::bitwise_or(mask_r1, mask_r2, mask_r);

        cv::inRange(hsv, cv::Scalar(h_low_b, s_low_b, v_low_b), cv::Scalar(h_high_b, s_high_b, v_high_b), mask_b);
        cv::inRange(hsv, cv::Scalar(h_low_y, s_low_y, v_low_y), cv::Scalar(h_high_y, s_high_y, v_high_y), mask_y);

        // --- 色ごとのマスク統合 ---
        // cv::bitwise_or(mask_r, mask_b, mask);
        // cv::bitwise_or(mask, mask_y, mask);

        // --- ノイズ除去 ---
        cv::morphologyEx(mask_r, mask_r, cv::MORPH_OPEN, cv::Mat(), cv::Point(-1,-1), 2);
        cv::morphologyEx(mask_r, mask_r, cv::MORPH_CLOSE, cv::Mat(), cv::Point(-1,-1), 2);

        cv::morphologyEx(mask_b, mask_b, cv::MORPH_OPEN, cv::Mat(), cv::Point(-1,-1), 2);
        cv::morphologyEx(mask_b, mask_b, cv::MORPH_CLOSE, cv::Mat(), cv::Point(-1,-1), 2);

        cv::morphologyEx(mask_y, mask_y, cv::MORPH_OPEN, cv::Mat(), cv::Point(-1,-1), 2);
        cv::morphologyEx(mask_y, mask_y, cv::MORPH_CLOSE, cv::Mat(), cv::Point(-1,-1), 2);

        // --- 確認用ウィンドウ ---
        if(debug_mode){
            cv::imshow("mask_r", mask_r);
            cv::imshow("mask_b", mask_b);
            cv::imshow("mask_y", mask_y);
        }
        


        std::vector<std::vector<cv::Point>> contours_r, contours_b, contours_y;
        cv::findContours(mask_r, contours_r, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
        cv::findContours(mask_b, contours_b, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
        cv::findContours(mask_y, contours_y, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        for (const auto& contour : contours_r) {
            double area = cv::contourArea(contour);
            if (area < 300 || 640 * 480 / 2 < area) continue;
            double perimeter = cv::arcLength(contour, true);
            double circularity = 4 * CV_PI * area / (perimeter * perimeter);
            if (circularity < 0.7) continue;

            cv::Moments mu = cv::moments(contour);
            cv::Point2f center(mu.m10 / mu.m00, mu.m01 / mu.m00);
            float radius_px;
            cv::minEnclosingCircle(contour, center, radius_px);

            // === 平均色で色判定 ===
            cv::Mat mask_contour = cv::Mat::zeros(mask.size(), CV_8UC1);
            cv::drawContours(mask_contour, std::vector<std::vector<cv::Point>>{contour}, -1, 255, -1);
            cv::Scalar mean_color = cv::mean(hsv, mask_contour);
            double hue = mean_color[0];

            std::string color = "red";

            // --- PnP幾何モデルでカメラ座標系3D位置を算出 ---
            double Z_cam = (fy * ball_radius_m) / radius_px;
            double X_cam = -(center.x - cx) * Z_cam / fx;
            double Y_cam = -(center.y - cy) * Z_cam / fy;

            // --- カメラ→ロボット座標変換 ---
            // カメラ位置・姿勢（仮定：後で変更可能）
            double theta_x = 30.0 * M_PI / 180.0; // 下向き20度
            double theta_y = 0.0;
            double theta_z = 0.0;
            double x_0 = 0; //横オフセット[m]
            double y_0 = 0.48; //上下オフセット[m]
            double z_0 = 0.0; //前後オフセット[m]


            double X_robot_ = X_cam + x_0;
            double Y_robot_ = Y_cam*cos(theta_x) - Z_cam*sin(theta_x) + y_0;
            double Z_robot_ = Y_cam*sin(theta_x) + Z_cam*cos(theta_x) + z_0;
            double X_robot = -X_robot_;
            double Y_robot = Z_robot_;
            double Z_robot =  Y_robot_;
            

            // --- 結果出力 ---
            std::cout << color << " ball: "
                    << "Camera(XYZ)=(" << X_cam << ", " << Y_cam << ", " << Z_cam << ") "
                    << "Robot(XYZ)=(" << X_robot << ", " << Y_robot << ", " << Z_robot << ")\n";



            // === 結果表示 ===

            if(debug_mode){
                cv::circle(und, center, (int)radius_px, cv::Scalar(0, 255, 0), 2);
                cv::putText(und, color, center + cv::Point2f(5, -5),
                            cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 255, 255), 2);
            }


            // === ROS2送信 ===
            ball_detector::msg::Ball msg;
            msg.header.stamp = node->now();
            msg.header.frame_id = "robot_base";
            
            msg.position.x = X_robot;
            msg.position.y = Y_robot;
            msg.position.z = Z_robot;
            
            msg.color = color;  // "red" / "blue" / "yellow"
            
            pub->publish(msg);
            
        }
        for (const auto& contour : contours_b) {
            double area = cv::contourArea(contour);
            if (area < 300 || 640 * 480 / 2 < area) continue;
            double perimeter = cv::arcLength(contour, true);
            double circularity = 4 * CV_PI * area / (perimeter * perimeter);
            if (circularity < 0.7) continue;

            cv::Moments mu = cv::moments(contour);
            cv::Point2f center(mu.m10 / mu.m00, mu.m01 / mu.m00);
            float radius_px;
            cv::minEnclosingCircle(contour, center, radius_px);

            // === 平均色で色判定 ===
            cv::Mat mask_contour = cv::Mat::zeros(mask.size(), CV_8UC1);
            cv::drawContours(mask_contour, std::vector<std::vector<cv::Point>>{contour}, -1, 255, -1);
            cv::Scalar mean_color = cv::mean(hsv, mask_contour);
            double hue = mean_color[0];

            std::string color = "blue";

            // --- PnP幾何モデルでカメラ座標系3D位置を算出 ---
            double Z_cam = (fy * ball_radius_m) / radius_px;
            double X_cam = -(center.x - cx) * Z_cam / fx;
            double Y_cam = -(center.y - cy) * Z_cam / fy;

            // --- カメラ→ロボット座標変換 ---
            // カメラ位置・姿勢（仮定：後で変更可能）
            double theta_x = 30.0 * M_PI / 180.0; // 下向き20度
            double theta_y = 0.0;
            double theta_z = 0.0;
            double x_0 = 0; //横オフセット[m]
            double y_0 = 0.48; //上下オフセット[m]
            double z_0 = 0.0; //前後オフセット[m]


            double X_robot_ = X_cam + x_0;
            double Y_robot_ = Y_cam*cos(theta_x) - Z_cam*sin(theta_x) + y_0;
            double Z_robot_ = Y_cam*sin(theta_x) + Z_cam*cos(theta_x) + z_0;
            double X_robot = -X_robot_;
            double Y_robot = Z_robot_;
            double Z_robot =  Y_robot_;
            

            // --- 結果出力 ---
            std::cout << color << " ball: "
                    << "Camera(XYZ)=(" << X_cam << ", " << Y_cam << ", " << Z_cam << ") "
                    << "Robot(XYZ)=(" << X_robot << ", " << Y_robot << ", " << Z_robot << ")\n";



            // === 結果表示 ===

            if(debug_mode){
                cv::circle(und, center, (int)radius_px, cv::Scalar(0, 255, 0), 2);
                cv::putText(und, color, center + cv::Point2f(5, -5),
                            cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 255, 255), 2);
            }


            // === ROS2送信 ===
            ball_detector::msg::Ball msg;
            msg.header.stamp = node->now();
            msg.header.frame_id = "robot_base";
            
            msg.position.x = X_robot;
            msg.position.y = Y_robot;
            msg.position.z = Z_robot;
            
            msg.color = color;  // "red" / "blue" / "yellow"
            
            pub->publish(msg);
            
        }
        for (const auto& contour : contours_y) {
            double area = cv::contourArea(contour);
            if (area < 300 || 640 * 480 / 2 < area) continue;
            double perimeter = cv::arcLength(contour, true);
            double circularity = 4 * CV_PI * area / (perimeter * perimeter);
            if (circularity < 0.7) continue;

            cv::Moments mu = cv::moments(contour);
            cv::Point2f center(mu.m10 / mu.m00, mu.m01 / mu.m00);
            float radius_px;
            cv::minEnclosingCircle(contour, center, radius_px);

            // === 平均色で色判定 ===
            cv::Mat mask_contour = cv::Mat::zeros(mask.size(), CV_8UC1);
            cv::drawContours(mask_contour, std::vector<std::vector<cv::Point>>{contour}, -1, 255, -1);
            cv::Scalar mean_color = cv::mean(hsv, mask_contour);
            double hue = mean_color[0];

            std::string color = "yellow";

            // --- PnP幾何モデルでカメラ座標系3D位置を算出 ---
            double Z_cam = (fy * ball_radius_m) / radius_px;
            double X_cam = -(center.x - cx) * Z_cam / fx;
            double Y_cam = -(center.y - cy) * Z_cam / fy;

            // --- カメラ→ロボット座標変換 ---
            // カメラ位置・姿勢（仮定：後で変更可能）
            double theta_x = 30.0 * M_PI / 180.0; // 下向き20度
            double theta_y = 0.0;
            double theta_z = 0.0;
            double x_0 = 0; //横オフセット[m]
            double y_0 = 0.48; //上下オフセット[m]
            double z_0 = 0.0; //前後オフセット[m]


            double X_robot_ = X_cam + x_0;
            double Y_robot_ = Y_cam*cos(theta_x) - Z_cam*sin(theta_x) + y_0;
            double Z_robot_ = Y_cam*sin(theta_x) + Z_cam*cos(theta_x) + z_0;
            double X_robot = -X_robot_;
            double Y_robot = Z_robot_;
            double Z_robot =  Y_robot_;
            

            // --- 結果出力 ---
            std::cout << color << " ball: "
                    << "Camera(XYZ)=(" << X_cam << ", " << Y_cam << ", " << Z_cam << ") "
                    << "Robot(XYZ)=(" << X_robot << ", " << Y_robot << ", " << Z_robot << ")\n";



            // === 結果表示 ===

            if(debug_mode){
                cv::circle(und, center, (int)radius_px, cv::Scalar(0, 255, 0), 2);
                cv::putText(und, color, center + cv::Point2f(5, -5),
                            cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 255, 255), 2);
            }


            // === ROS2送信 ===
            ball_detector::msg::Ball msg;
            msg.header.stamp = node->now();
            msg.header.frame_id = "robot_base";

            msg.position.x = X_robot;
            msg.position.y = Y_robot;
            msg.position.z = Z_robot;

            msg.color = color;  // "red" / "blue" / "yellow"

            pub->publish(msg);

        }


        if(debug_mode){
            cv::imshow("undistorted", und);
        }
        
        if (cv::waitKey(1) == 'q') break;
        rclcpp::spin_some(node);
    }

    rclcpp::shutdown();
    return 0;
}
