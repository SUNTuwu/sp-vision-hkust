#include <cassert>
#include <opencv2/opencv.hpp>
#include "tasks/auto_aim/yolo.hpp"
int main(int argc, char **argv) {
  assert(argc == 2);
  auto_aim::YOLO yolo(argv[1], false);
  // Exercise model loading, full-frame resizing, inference and postprocessing.
  const cv::Mat image(1080, 1440, CV_8UC3, cv::Scalar(0, 0, 0));
  assert(yolo.detect(image).empty());
}
