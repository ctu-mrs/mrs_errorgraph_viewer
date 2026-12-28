/* includes //{ */

#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <optional>
#include <vector>

#include <unistd.h>

#include <rclcpp/rclcpp.hpp>

#include <opencv2/core/core.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include <mrs_lib/node.h>
#include <mrs_lib/param_loader.h>
#include <mrs_lib/subscriber_handler.h>
#include <mrs_lib/timer_handler.h>

#include <mrs_msgs/msg/errorgraph.hpp>

#include <mrs_errorgraph_viewer/errorgraph_dot.h>

//}

namespace mrs_errorgraph_viewer
{

/* class ErrorgraphViewer //{ */

class ErrorgraphViewer : public mrs_lib::Node {
public:
  ErrorgraphViewer();
  ~ErrorgraphViewer();

private:
  rclcpp::Node::SharedPtr node_;

  rclcpp::CallbackGroup::SharedPtr cbkgrp_subs_;
  rclcpp::CallbackGroup::SharedPtr cbkgrp_timers_;

  double image_scale_ = 1.0;

  std::string dot_file_; // temporary file for the dot program

  // Lays out the graph with the dot program. It runs in a new process every time: the layout of the Graphviz library is not deterministic
  // within one process (e.g. the order of the clusters changes from call to call).
  std::optional<cv::Mat> renderDot(const std::string &graph_dot) {
    std::ofstream(dot_file_) << graph_dot;
    FILE *pipe = popen(("dot -Tpng " + dot_file_).c_str(), "r");
    if (pipe == nullptr) {
      return std::nullopt;
    }
    std::vector<uchar> png;
    uchar              buffer[65536];
    for (size_t n; (n = fread(buffer, 1, sizeof(buffer), pipe)) > 0;) {
      png.insert(png.end(), buffer, buffer + n);
    }
    if (pclose(pipe) != 0 || png.empty()) {
      return std::nullopt;
    }
    cv::Mat image = cv::imdecode(png, cv::ImreadModes::IMREAD_COLOR);
    if (image.empty()) {
      return std::nullopt;
    }
    return image;
  }

  // | ---------------------- ROS subscribers --------------------- |

  // the graph DiagnosticsManager publishes
  mrs_lib::SubscriberHandler<mrs_msgs::msg::Errorgraph> sh_errorgraph_;

  // | ----------------------- main timer ----------------------- |

  // runs in its own thread, so rendering does not block the subscriber
  std::shared_ptr<mrs_lib::ThreadTimer> timer_main_;
  void                                  timerMain() {
    if (!sh_errorgraph_.hasMsg()) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000, "[ErrorgraphViewer]: waiting for the errorgraph from DiagnosticsManager");
      return;
    }

    // DiagnosticsManager publishes it at 2 Hz, keep drawing the last one if it stops
    if ((node_->get_clock()->now() - sh_errorgraph_.lastMsgTime()).seconds() > 3.0) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000, "[ErrorgraphViewer]: the errorgraph from DiagnosticsManager is not updated");
    }

    const auto image = renderDot(errorgraph_dot(*sh_errorgraph_.getMsg()));
    if (image) {
      cv::Mat scaled;
      cv::resize(*image, scaled, {}, image_scale_, image_scale_, cv::INTER_LINEAR);
      cv::imshow("Errorgraph visualization", scaled);
    } else {
      RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000, "[ErrorgraphViewer]: could not lay out the graph with the dot program");
    }

    const int key = cv::waitKey(10);
    switch (key) {
    case '+':
      image_scale_ *= 1.2;
      break;
    case '-':
      image_scale_ /= 1.2;
      break;
    case '=':
      image_scale_ = 1.0;
      break;
    default:
      break;
    }
    image_scale_ = std::clamp(image_scale_, 1e-1, 1e1);
  }
};
//}

/* ErrorgraphViewer() //{ */

ErrorgraphViewer::ErrorgraphViewer() : mrs_lib::Node("errorgraph_viewer"), node_(this_node_ptr()) {

  /* load parameters */
  mrs_lib::ParamLoader param_loader(node_, "ErrorgraphViewer");

  param_loader.addYamlFileFromParam("config");

  const auto main_timer_rate = param_loader.loadParam2<double>("main_timer_rate");

  if (!param_loader.loadedSuccessfully()) {
    RCLCPP_ERROR(node_->get_logger(), "[ErrorgraphViewer]: Could not load all parameters!");
    rclcpp::shutdown();
    return;
  }

  if (std::system("dot -V > /dev/null 2>&1") != 0) {
    RCLCPP_ERROR(node_->get_logger(), "[ErrorgraphViewer]: The dot program was not found, install the graphviz package!");
    rclcpp::shutdown();
    return;
  }

  char      dot_file[] = "/tmp/errorgraph_viewer_XXXXXX";
  const int fd         = mkstemp(dot_file);
  if (fd < 0) {
    RCLCPP_ERROR(node_->get_logger(), "[ErrorgraphViewer]: Could not create a temporary file for the dot program!");
    rclcpp::shutdown();
    return;
  }
  close(fd);
  dot_file_ = dot_file;

  cbkgrp_subs_   = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  cbkgrp_timers_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  // | ----------------------- subscribers ---------------------- |

  mrs_lib::SubscriberHandlerOptions shopts(node_);
  shopts.node_name  = "ErrorgraphViewer";
  shopts.threadsafe = true;
  shopts.autostart  = true;

  shopts.subscription_options.callback_group = cbkgrp_subs_;

  sh_errorgraph_ = mrs_lib::SubscriberHandler<mrs_msgs::msg::Errorgraph>(shopts, "~/in/errorgraph");

  // | ------------------------- timers ------------------------- |

  mrs_lib::TimerHandlerOptions timer_opts(node_);
  timer_opts.callback_group = cbkgrp_timers_;

  timer_main_ = std::make_shared<mrs_lib::ThreadTimer>(timer_opts, rclcpp::Rate(main_timer_rate), std::bind(&ErrorgraphViewer::timerMain, this));

  // | --------------------- finish the init -------------------- |

  RCLCPP_INFO(node_->get_logger(), "[ErrorgraphViewer]: initialized");
  RCLCPP_INFO(node_->get_logger(), "[ErrorgraphViewer]: --------------------");
}

//}

/* ~ErrorgraphViewer() //{ */

ErrorgraphViewer::~ErrorgraphViewer() {
  // stop the timer first, so that it does not write the file again
  timer_main_.reset();
  if (!dot_file_.empty()) {
    std::remove(dot_file_.c_str());
  }
}

//}

} // namespace mrs_errorgraph_viewer

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  auto viewer = std::make_shared<mrs_errorgraph_viewer::ErrorgraphViewer>();
  // the constructor shuts down ROS if it fails
  if (rclcpp::ok()) {
    rclcpp::spin(viewer->get_node_base_interface());
  }
  rclcpp::shutdown();
  return 0;
}
