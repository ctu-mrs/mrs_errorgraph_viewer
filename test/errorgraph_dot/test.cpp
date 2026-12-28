#include <gtest/gtest.h>

#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include <mrs_errorgraph_viewer/errorgraph_dot.h>

using mrs_errorgraph_viewer::errorgraph_dot;
using element_msg_t = mrs_msgs::msg::ErrorgraphGraphElement;
using error_msg_t   = mrs_msgs::msg::ErrorgraphError;

namespace
{

/* helpers //{ */

mrs_msgs::msg::ErrorgraphNodeID node_id(const std::string &node, const std::string &component) {
  mrs_msgs::msg::ErrorgraphNodeID id;
  id.node      = node;
  id.component = component;
  return id;
}

error_msg_t general_error(const std::string &description) {
  error_msg_t error;
  error.type        = error_msg_t::TYPE_GENERAL;
  error.description = description;
  return error;
}

error_msg_t waiting_for_node_error(const std::string &node, const std::string &component) {
  error_msg_t error;
  error.type            = error_msg_t::TYPE_WAITING_FOR_NODE;
  error.waited_for_node = node_id(node, component);
  return error;
}

error_msg_t waiting_for_topic_error(const std::string &topic) {
  error_msg_t error;
  error.type             = error_msg_t::TYPE_WAITING_FOR_TOPIC;
  error.waited_for_topic = topic;
  return error;
}

// a node that reported 0.5 s before the graph (see make_graph())
element_msg_t node(const uint32_t id, const std::string &name, const std::string &component, const std::vector<error_msg_t> &errors = {},
                   const std::vector<uint32_t> &waiting_for = {}) {
  element_msg_t element;
  element.id            = id;
  element.type          = element_msg_t::TYPE_NODE;
  element.source_node   = node_id(name, component);
  element.stamp.sec     = 9;
  element.stamp.nanosec = 500000000;
  element.errors        = errors;
  element.waiting_for   = waiting_for;
  return element;
}

element_msg_t topic(const uint32_t id, const std::string &name, const mrs_msgs::msg::ErrorgraphNodeID &expected_publisher = mrs_msgs::msg::ErrorgraphNodeID()) {
  element_msg_t element;
  element.id                 = id;
  element.type               = element_msg_t::TYPE_TOPIC;
  element.topic_name         = name;
  element.expected_publisher = expected_publisher;
  return element;
}

mrs_msgs::msg::Errorgraph make_graph(const std::vector<element_msg_t> &elements) {
  mrs_msgs::msg::Errorgraph graph;
  graph.stamp.sec = 10;
  graph.elements  = elements;
  return graph;
}

size_t count(const std::string &text, const std::string &what) {
  size_t n = 0;
  for (size_t pos = text.find(what); pos != std::string::npos; pos = text.find(what, pos + what.size())) {
    n++;
  }
  return n;
}

// Graphviz accepts the DOT (checked only if the dot program is installed)
void expect_valid_dot(const std::string &dot) {
  if (std::system("dot -V >/dev/null 2>&1") != 0) {
    return;
  }
  FILE *pipe = popen("dot -Tsvg -o /dev/null", "w");
  ASSERT_NE(pipe, nullptr);
  std::fwrite(dot.data(), 1, dot.size(), pipe);
  EXPECT_EQ(pclose(pipe), 0) << dot;
}

//}

} // namespace

/* TEST(ErrorgraphDot, clusters) //{ */

TEST(ErrorgraphDot, clusters) {
  // "gps" (error) heads a cluster with the cluster "sub", headed by the healthy root "gps/sub"; "sub" must set its own style, as a
  // cluster inherits it from its parent; "gps/sub/leaf" waits for its own head
  const std::string dot = errorgraph_dot(make_graph({
      node(1, "estimation", "gps", {general_error("broken"), waiting_for_topic_error("/some/topic")}, {7}),
      node(2, "estimation", "gps/sub/leaf", {waiting_for_node_error("estimation", "gps")}, {1}),
      node(3, "estimation", "gps/sub"),
      node(4, "uav", "main", {waiting_for_node_error("estimation", "gps")}, {1}),
      // empty name parts must not produce empty tags or empty lines
      node(5, "odd", "a//b"),
      node(6, "odd", ""),
      topic(7, "/some/topic"),
  }));

  EXPECT_EQ(dot.find("<B></B>"), std::string::npos);
  EXPECT_EQ(dot.find("<U></U>"), std::string::npos);
  EXPECT_EQ(dot.find("<<BR/>"), std::string::npos);
  EXPECT_EQ(dot.find("<BR/>>"), std::string::npos);

  // the line after the label of a cluster holds its color and style
  const auto cluster_style = [&dot](const std::string &label) {
    const size_t pos = dot.find("label=<<B>" + label + "</B>");
    if (pos == std::string::npos) {
      return std::string();
    }
    const size_t begin = dot.find('\n', pos) + 1;
    return dot.substr(begin, dot.find('\n', begin) - begin);
  };

  EXPECT_NE(cluster_style("gps").find("color=red style=solid penwidth=1"), std::string::npos);
  // a root head has a thick border
  EXPECT_NE(cluster_style("sub").find("color=black style=solid penwidth=2"), std::string::npos);

  // the edges of the head "gps" end at its cluster border: lhead from "uav.main", ltail to the topic (ids parsed from the DOT:
  // "subgraph <id>" precedes a cluster label, the head is the invisible point after the cluster style)
  const auto line_start = [&dot](const size_t pos) { return dot.rfind('\n', pos) + 1; };
  const auto first_word = [&dot](const size_t begin) {
    const size_t first = dot.find_first_not_of(' ', begin);
    return dot.substr(first, dot.find(' ', first) - first);
  };
  const auto   element_id = [&](const std::string &name) { return first_word(line_start(dot.find("[label=<<B><U>" + name + "</U></B>"))); };
  const size_t gps_label  = dot.find("label=<<B>gps</B>");
  ASSERT_NE(gps_label, std::string::npos);
  const size_t      gps_subgraph = dot.rfind("subgraph ", gps_label) + std::string("subgraph ").size();
  const std::string gps_cluster  = dot.substr(gps_subgraph, dot.find('\n', gps_subgraph) - gps_subgraph);
  const std::string gps          = first_word(dot.find('\n', dot.find('\n', gps_label) + 1) + 1);
  const auto        edge         = [&dot](const std::string &from, const std::string &to) {
    const size_t pos = dot.find("  " + from + " -> " + to + " ");
    return pos == std::string::npos ? std::string() : dot.substr(pos, dot.find('\n', pos) - pos);
  };
  EXPECT_NE(dot.find(gps + " [shape=point style=invis]"), std::string::npos);
  EXPECT_NE(edge(element_id("main"), gps).find("lhead=" + gps_cluster), std::string::npos);
  EXPECT_NE(edge(gps, element_id("/some/topic")).find("ltail=" + gps_cluster), std::string::npos);
  // an element inside the cluster connects to the head itself
  const std::string leaf_edge = edge(element_id("leaf"), gps);
  EXPECT_FALSE(leaf_edge.empty());
  EXPECT_EQ(leaf_edge.find("lhead"), std::string::npos);

  expect_valid_dot(dot);
}

//}

/* TEST(ErrorgraphDot, escapes_labels) //{ */

TEST(ErrorgraphDot, escapes_labels) {
  const std::string dot = errorgraph_dot(make_graph({
      node(1, "node", "a<b", {general_error("x < 5 & \"y\" > 3")}),
      node(2, "node", "c", {waiting_for_topic_error("/t<1>")}, {3}),
      topic(3, "/t<1>", node_id("pub&", "main")),
  }));

  EXPECT_NE(dot.find("a&lt;b"), std::string::npos);
  EXPECT_NE(dot.find("x &lt; 5 &amp; &quot;y&quot; &gt; 3"), std::string::npos);
  EXPECT_NE(dot.find("/t&lt;1&gt;"), std::string::npos);
  EXPECT_NE(dot.find("expected from pub&amp;.main"), std::string::npos);
  EXPECT_EQ(dot.find("x < 5"), std::string::npos);

  expect_valid_dot(dot);
}

//}

/* TEST(ErrorgraphDot, topic_has_no_age) //{ */

TEST(ErrorgraphDot, topic_has_no_age) {
  // a topic never reports by itself, so only the node waiting for it has an age
  const std::string dot = errorgraph_dot(make_graph({
      node(1, "waiting_node", "component", {waiting_for_topic_error("/some/topic")}, {2}),
      topic(2, "/some/topic"),
  }));

  ASSERT_NE(dot.find("waiting_node"), std::string::npos);
  ASSERT_NE(dot.find("/some/topic"), std::string::npos);
  EXPECT_EQ(count(dot, "age:"), 1u);
  // the age is the time from the node's last report to the graph's stamp
  EXPECT_NE(dot.find("age: 0.5 s"), std::string::npos);

  expect_valid_dot(dot);
}

//}

/* TEST(ErrorgraphDot, empty_graph) //{ */

TEST(ErrorgraphDot, empty_graph) {
  const std::string dot = errorgraph_dot(mrs_msgs::msg::Errorgraph{});

  EXPECT_EQ(dot, "digraph G\n{\n  ordering=out;\n  compound=true;\n}");

  expect_valid_dot(dot);
}

//}

/* TEST(ErrorgraphDot, unknown_waiting_for_id_is_skipped) //{ */

TEST(ErrorgraphDot, unknown_waiting_for_id_is_skipped) {
  const std::string dot = errorgraph_dot(make_graph({node(1, "node", "main", {waiting_for_node_error("gone", "main")}, {999})}));

  EXPECT_NE(dot.find("main"), std::string::npos);
  EXPECT_EQ(dot.find("-> 999"), std::string::npos);

  expect_valid_dot(dot);
}

//}

/* TEST(ErrorgraphDot, loop) //{ */

TEST(ErrorgraphDot, loop) {
  const std::string dot = errorgraph_dot(make_graph({
      node(1, "a", "main", {waiting_for_node_error("b", "main")}, {2}),
      node(2, "b", "main", {waiting_for_node_error("a", "main")}, {1}),
  }));

  EXPECT_NE(dot.find("  1 -> 2 "), std::string::npos);
  EXPECT_NE(dot.find("  2 -> 1 "), std::string::npos);

  expect_valid_dot(dot);
}

//}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
