/* includes //{ */

#include <fstream>
#include <sstream>

#include <rclcpp/rclcpp.hpp>

#include <opencv2/core/core.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include <graphviz/gvc.h>

#include <mrs_lib/node.h>
#include <mrs_lib/param_loader.h>
#include <mrs_lib/subscriber_handler.h>
#include <mrs_lib/timer_handler.h>

#include <mrs_lib/errorgraph/errorgraph.h>

#include <mrs_msgs/msg/errorgraph_element.hpp>

//}

namespace mrs_errorgraph_viewer
{

/* class ErrorgraphViewer //{ */

class ErrorgraphViewer : public mrs_lib::Node {
private:
  using errorgraph_element_msg_t = mrs_msgs::msg::ErrorgraphElement;

public:
  ErrorgraphViewer();

private:
  rclcpp::Node::SharedPtr node_;

  rclcpp::CallbackGroup::SharedPtr cbkgrp_subs_;
  rclcpp::CallbackGroup::SharedPtr cbkgrp_timers_;

  std::mutex                      errorgraph_mtx_;
  mrs_lib::errorgraph::Errorgraph errorgraph_;

  double image_scale_ = 1.0;

  // mini-helper struct to properly release the Graphviz context
  struct GVC_deleter_t
  {
    void operator()(GVC_t *p) {
      gvFreeContext(p);
    }
  };
  std::unique_ptr<GVC_t, GVC_deleter_t> graphviz_context_;

  // | ---------------------- ROS subscribers --------------------- |

  mrs_lib::SubscriberHandler<errorgraph_element_msg_t> sh_errorgraph_;

  // | ----------------------- main timer ----------------------- |

  // runs in its own thread, so rendering does not block the subscriber
  std::shared_ptr<mrs_lib::ThreadTimer> timer_main_;
  void                                  timerMain() {
    // Write the current errorgraph to a string in the dot format (only this needs the lock)
    std::string graph_dot;
    {
      std::scoped_lock  lck(errorgraph_mtx_);
      std::stringstream ss;
      errorgraph_.write_dot(ss);
      graph_dot = ss.str();
    }
    // load the errorgraph to Graphviz from the string
    graph_t *g = agmemread(graph_dot.c_str());

    // use Graphviz to generate a PNG image of the graph
    gvLayout(graphviz_context_.get(), g, "dot");
    char        *raw_png_data;
    unsigned int raw_png_data_len;
    gvRenderData(graphviz_context_.get(), g, "png", &raw_png_data, &raw_png_data_len);
    gvFreeLayout(graphviz_context_.get(), g);
    agclose(g);

    // wrap the raw PNG data without copying and decode it
    const cv::Mat raw_data(1, raw_png_data_len, CV_8UC1, raw_png_data);
    cv::Mat       image = cv::imdecode(raw_data, cv::ImreadModes::IMREAD_COLOR);
    gvFreeRenderData(raw_png_data);
    cv::resize(image, image, {}, image_scale_, image_scale_, cv::INTER_LINEAR);
    cv::imshow("Errorgraph visualization", image);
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

  // | ----------------- error message callback ----------------- |
  void cbkElement(const errorgraph_element_msg_t::ConstSharedPtr element_msg) {
    std::scoped_lock lck(errorgraph_mtx_);
    errorgraph_.add_element_from_msg(*element_msg);
  }
};
//}

/* ErrorgraphViewer() //{ */

ErrorgraphViewer::ErrorgraphViewer() : mrs_lib::Node("errorgraph_viewer"), node_(this_node_ptr()), errorgraph_(node_->get_clock()) {

  /* load parameters */
  mrs_lib::ParamLoader param_loader(node_, "ErrorgraphViewer");

  param_loader.addYamlFileFromParam("config");

  const auto main_timer_rate = param_loader.loadParam2<double>("main_timer_rate");

  if (!param_loader.loadedSuccessfully()) {
    RCLCPP_ERROR(node_->get_logger(), "[ErrorgraphViewer]: Could not load all parameters!");
    rclcpp::shutdown();
    return;
  }

  graphviz_context_ = std::unique_ptr<GVC_t, GVC_deleter_t>(gvContext());

  cbkgrp_subs_   = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  cbkgrp_timers_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  // | ----------------------- subscribers ---------------------- |

  mrs_lib::SubscriberHandlerOptions shopts(node_);
  shopts.node_name  = "ErrorgraphViewer";
  shopts.threadsafe = true;
  shopts.autostart  = true;

  shopts.subscription_options.callback_group = cbkgrp_subs_;

  sh_errorgraph_ = mrs_lib::SubscriberHandler<errorgraph_element_msg_t>(shopts, "~/in/errors", &ErrorgraphViewer::cbkElement, this);

  // | ------------------------- timers ------------------------- |

  mrs_lib::TimerHandlerOptions timer_opts(node_);
  timer_opts.callback_group = cbkgrp_timers_;

  timer_main_ = std::make_shared<mrs_lib::ThreadTimer>(timer_opts, rclcpp::Rate(main_timer_rate), std::bind(&ErrorgraphViewer::timerMain, this));

  // | --------------------- finish the init -------------------- |

  RCLCPP_INFO(node_->get_logger(), "[ErrorgraphViewer]: initialized");
  RCLCPP_INFO(node_->get_logger(), "[ErrorgraphViewer]: --------------------");
}

//}

} // namespace mrs_errorgraph_viewer

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  auto viewer = std::make_shared<mrs_errorgraph_viewer::ErrorgraphViewer>();
  rclcpp::spin(viewer->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
