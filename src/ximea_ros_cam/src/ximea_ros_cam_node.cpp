/* Copyright © 2023 Tactical Research Pty Ltd - All Rights Reserved
* This source code has been developed as (Foreground) Project IP
 * as part of University of Canberra contract for the supply of goods and services,
* with Tactical Research Pty Ltd, executed 14 June 2021.
* You may use, distribute and modify this code under the
* terms of Section 14 of the Contract, specifically refer to
* Paragraphs 14.3 Licenses and 14.5 Commercialisation.
* 
* 
* Copyright (c) 2017 WAVE Laboratory
*/

#include <rclcpp/rclcpp.hpp>
#include <string>

#include "ximea_ros_cam/ximea_ros_cam.hpp"

// Nodelet loading
int main(int argc, char** argv) {
    // Init node
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ximea_ros_cam::XimeaROSCam>());
    rclcpp::shutdown();
    return 0;
}
