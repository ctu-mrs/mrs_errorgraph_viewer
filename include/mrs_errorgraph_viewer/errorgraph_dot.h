#pragma once

#include <string>

#include <mrs_msgs/msg/errorgraph.hpp>

namespace mrs_errorgraph_viewer
{

// The graph in the DOT language of Graphviz: a cluster per node, nested by the '/'-separated parts of the component (e.g. the component
// "gps_baro/correction" in the cluster "gps_baro"); an element whose component is a cluster heads it: its status goes to the cluster label
// and its edges end at the cluster border. Red: errors or not reported yet, dashed: not reporting, box / thick border: waits for nothing,
// diamond: a topic. Edges to the elements waited for (ids missing from the graph are skipped).
std::string errorgraph_dot(const mrs_msgs::msg::Errorgraph &graph);

} // namespace mrs_errorgraph_viewer
