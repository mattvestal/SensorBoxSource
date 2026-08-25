#include <opencv2/opencv.hpp>
#include <iostream>

int main(int argc, char** argv) {
    // Specify the video device (e.g., /dev/video2)
    std::string video_device = "/dev/video0";

    // Open the video device using OpenCV
    cv::VideoCapture cap(video_device, cv::CAP_V4L2); // Use CAP_V4L2 for Video4Linux2
    if (!cap.isOpened()) {
        std::cerr << "Error: Unable to open video device: " << video_device << std::endl;
        return -1;
    }

    // Set camera properties (optional)
    cap.set(cv::CAP_PROP_FRAME_WIDTH, 640);  // Set width
    cap.set(cv::CAP_PROP_FRAME_HEIGHT, 512); // Set height
    cap.set(cv::CAP_PROP_FPS, 30);           // Set frame rate

    // Create a window to display the video
    cv::namedWindow("UVC Camera", cv::WINDOW_AUTOSIZE);

    cv::Mat frame;
    while (true) {
        // Capture a frame from the camera
        cap >> frame;

        // Check if the frame is empty
        if (frame.empty()) {
            std::cerr << "Error: Captured empty frame" << std::endl;
            break;
        }

        // Display the frame
        cv::imshow("UVC Camera", frame);

        // Exit on 'q' key press
        if (cv::waitKey(1) == 'q') {
            break;
        }
    }

    // Release the camera and close the window
    cap.release();
    cv::destroyAllWindows();

    return 0;
}