#include <mrs_errorgraph_viewer/errorgraph_dot.h>

#include <algorithm>
#include <cstdio>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <rclcpp/time.hpp>

namespace mrs_errorgraph_viewer
{

namespace
{

using element_t = mrs_msgs::msg::ErrorgraphGraphElement;
using error_t   = mrs_msgs::msg::ErrorgraphError;

/* helpers //{ */

// the text escaped for an HTML label
std::string escape(const std::string &text) {
  std::string ret;
  for (const char c : text) {
    switch (c) {
    case '&':
      ret += "&amp;";
      break;
    case '<':
      ret += "&lt;";
      break;
    case '>':
      ret += "&gt;";
      break;
    case '"':
      ret += "&quot;";
      break;
    default:
      ret += c;
    }
  }
  return ret;
}

// the text escaped in bold (and underlined), nothing if empty (Graphviz rejects empty tags)
std::string bold(const std::string &text, const bool underline) {
  if (text.empty()) {
    return std::string();
  }
  return underline ? "<B><U>" + escape(text) + "</U></B>" : "<B>" + escape(text) + "</B>";
}

// the non-empty lines joined by line breaks
std::string join_lines(const std::vector<std::string> &lines) {
  std::string ret;
  for (const auto &line : lines) {
    if (line.empty()) {
      continue;
    }
    if (!ret.empty()) {
      ret += "<BR/>";
    }
    ret += line;
  }
  return ret;
}

bool is_topic(const element_t &element) {
  return element.type == element_t::TYPE_TOPIC;
}

bool is_waiting_for(const error_t &error) {
  return error.type == error_t::TYPE_WAITING_FOR_NODE || error.type == error_t::TYPE_WAITING_FOR_TOPIC;
}

bool is_no_error(const element_t &element) {
  return !element.not_reporting && element.errors.empty();
}

// waits for nothing
bool is_root(const element_t &element) {
  return element.waiting_for.empty();
}

// the status of an element: its age or the expected publisher of a topic, and its errors
std::vector<std::string> status(const element_t &element, const rclcpp::Time &now) {
  std::vector<std::string> lines;
  // topics never report, so only node elements have an age
  if (!is_topic(element)) {
    if (element.not_reporting) {
      lines.push_back("not reporting");
    } else {
      // a fixed number of decimals, so the label does not change its width on every redraw
      char age[32];
      std::snprintf(age, sizeof(age), "age: %.1f s", (now - rclcpp::Time(element.stamp)).seconds());
      lines.push_back(age);
    }
  } else if (!element.expected_publisher.node.empty() || !element.expected_publisher.component.empty()) {
    lines.push_back("expected from " + escape(element.expected_publisher.node + "." + element.expected_publisher.component));
  }
  for (const auto &error : element.errors) {
    if (!is_waiting_for(error)) {
      lines.push_back(escape(error.description));
    }
  }
  return lines;
}

// the color and style of an element or of the cluster it heads (nullptr: no head); written even when default, as a cluster
// inherits them (and its penwidth) from its parent
std::string style(const element_t *element) {
  // red: errors or not reported yet, dashed: not reporting
  const bool error         = element != nullptr && !is_no_error(*element);
  const bool not_reporting = element != nullptr && element->not_reporting;
  return std::string(error ? "color=red" : "color=black") + (not_reporting ? " style=dashed" : " style=solid");
}

// the last '/'-separated part of a component
std::string last_part(const std::string &component) {
  return component.substr(component.rfind('/') + 1);
}

// the last part of a component (the other parts label its clusters), or the whole component if that part is empty
std::string component_label(const std::string &component) {
  const std::string last = last_part(component);
  return last.empty() ? component : last;
}

//}

/* struct cluster_t //{ */

struct cluster_t
{
  size_t                                            id = 0;
  std::map<std::string, std::unique_ptr<cluster_t>> clusters; ///< unique_ptr: std::map of an incomplete type is not portable
  std::vector<const element_t *>                    elements;
  const element_t                                  *head = nullptr; ///< The element whose component is this cluster (e.g. "gps_baro").

  cluster_t &child(const std::string &label) {
    auto &cluster = clusters[label];
    if (cluster == nullptr) {
      cluster = std::make_unique<cluster_t>();
    }
    return *cluster;
  }
};

//}

/* class layout_t //{ */

// the elements in a cluster per node, nested by the '/'-separated parts of the component; an element whose component is a cluster
// heads it: its status goes to the cluster label, its edges end at the cluster border
class layout_t {
public:
  explicit layout_t(const mrs_msgs::msg::Errorgraph &graph) : graph_(graph) {
    for (const auto &element : graph_.elements) {
      by_id_[element.id] = &element;
      if (is_topic(element)) {
        root_.elements.push_back(&element);
        continue;
      }
      cluster_t         *cluster   = &root_.child(element.source_node.node);
      const std::string &component = element.source_node.component;
      for (size_t begin = 0, end = component.find('/'); end != std::string::npos; begin = end + 1, end = component.find('/', begin)) {
        cluster = &cluster->child(component.substr(begin, end - begin));
      }
      cluster->elements.push_back(&element);
    }
    find_heads(root_, {});
  }

  void write(std::ostream &os) const {
    const rclcpp::Time now(graph_.stamp);
    write_cluster(os, root_, "  ", now);
    write_edges(os);
  }

private:
  const mrs_msgs::msg::Errorgraph                            &graph_;
  std::map<uint32_t, const element_t *>                       by_id_;
  cluster_t                                                   root_;
  std::map<const element_t *, const cluster_t *>              headed_;
  std::map<const element_t *, std::vector<const cluster_t *>> inside_; ///< The clusters each element is inside.
  size_t                                                      next_cluster_id_ = 0;

  void find_heads(cluster_t &cluster, const std::vector<const cluster_t *> &path) {
    for (auto it = cluster.elements.begin(); it != cluster.elements.end();) {
      const std::string &component  = (*it)->source_node.component;
      const auto         subcluster = !is_topic(**it) ? cluster.clusters.find(last_part(component)) : cluster.clusters.end();
      // (head == nullptr is defensive, elements are unique per node and component)
      if (subcluster != cluster.clusters.end() && subcluster->second->head == nullptr) {
        subcluster->second->head = *it;
        it                       = cluster.elements.erase(it);
      } else {
        inside_[*it] = path;
        ++it;
      }
    }
    for (auto &[label, subcluster_ptr] : cluster.clusters) {
      cluster_t &subcluster = *subcluster_ptr;
      subcluster.id         = next_cluster_id_++;
      auto subpath          = path;
      subpath.push_back(&subcluster);
      if (subcluster.head != nullptr) {
        headed_[subcluster.head] = &subcluster;
        inside_[subcluster.head] = subpath;
      }
      find_heads(subcluster, subpath);
    }
  }

  void write_cluster(std::ostream &os, const cluster_t &cluster, const std::string &indent, const rclcpp::Time &now) const {
    // a head is an invisible point, its cluster shows its status
    if (cluster.head != nullptr) {
      os << indent << cluster.head->id << " [shape=point style=invis];\n";
    }

    for (const auto *element : cluster.elements) {
      const std::string name  = is_topic(*element) ? element->topic_name : component_label(element->source_node.component);
      auto              lines = status(*element, now);
      lines.insert(lines.begin(), bold(name, true));
      os << indent << element->id << " [label=<" << join_lines(lines) << ">";

      // topic: diamond, root (waits for nothing): box, otherwise the default ellipse
      if (is_topic(*element)) {
        os << " shape=diamond";
      } else if (is_root(*element)) {
        os << " shape=box";
      }

      os << " " << style(element) << "];\n";
    }

    for (const auto &[label, subcluster_ptr] : cluster.clusters) {
      const cluster_t &subcluster = *subcluster_ptr;
      os << indent << "subgraph cluster_" << subcluster.id << "\n" << indent << "{\n";
      auto lines = subcluster.head != nullptr ? status(*subcluster.head, now) : std::vector<std::string>();
      lines.insert(lines.begin(), bold(label, false));
      os << indent << "  label=<" << join_lines(lines) << ">;\n";
      // a root head gets a thick border (a root element gets a box)
      const bool root_head = subcluster.head != nullptr && is_root(*subcluster.head);
      os << indent << "  " << style(subcluster.head) << (root_head ? " penwidth=2" : " penwidth=1") << ";\n";
      write_cluster(os, subcluster, indent + "  ", now);
      os << indent << "}\n";
    }
  }

  bool is_inside(const element_t *element, const cluster_t *cluster) const {
    const auto &path = inside_.at(element);
    return std::find(path.begin(), path.end(), cluster) != path.end();
  }

  // edges to the elements waited for; an edge of a head ends at its cluster border, unless the other end is inside the cluster
  void write_edges(std::ostream &os) const {
    for (const auto &element : graph_.elements) {
      for (const auto child_id : element.waiting_for) {
        const auto child_it = by_id_.find(child_id);
        if (child_it == by_id_.end()) {
          continue;
        }
        const element_t *child = child_it->second;
        os << "  " << element.id << " -> " << child->id << " [label=\"waiting for\"";
        if (const auto it = headed_.find(&element); it != headed_.end() && !is_inside(child, it->second)) {
          os << " ltail=cluster_" << it->second->id;
        }
        if (const auto it = headed_.find(child); it != headed_.end() && !is_inside(&element, it->second)) {
          os << " lhead=cluster_" << it->second->id;
        }
        os << "];\n";
      }
    }
  }
};

//}

} // namespace

/* errorgraph_dot() //{ */

std::string errorgraph_dot(const mrs_msgs::msg::Errorgraph &graph) {
  std::ostringstream os;
  os << "digraph G\n{\n  ordering=out;\n  compound=true;\n";
  layout_t(graph).write(os);
  os << "}";
  return os.str();
}

//}

} // namespace mrs_errorgraph_viewer
