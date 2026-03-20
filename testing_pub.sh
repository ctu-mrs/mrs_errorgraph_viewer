#!/bin/bash

ros2 topic pub --once /uav1/errors mrs_msgs/msg/ErrorgraphElement "{
  stamp: {sec: 0, nanosec: 0},
  source_node: {node: 'root1', component: 'comp1'},
  errors: [
    {stamp: {sec: 0, nanosec: 0}, type: 'waiting for hardware or something', waited_for_topic: '', waited_for_node: {node: '', component: ''}},
    {stamp: {sec: 0, nanosec: 0}, type: 'something broken', waited_for_topic: '', waited_for_node: {node: '', component: ''}}
  ]
}"

ros2 topic pub --once /uav1/errors mrs_msgs/msg/ErrorgraphElement "{
  stamp: {sec: 0, nanosec: 0},
  source_node: {node: 'leaf1', component: 'comp5'},
  errors: [
    {stamp: {sec: 0, nanosec: 0}, type: 'waiting_for_node', waited_for_topic: '', waited_for_node: {node: 'node1', component: 'comp1'}}
  ]
}"

ros2 topic pub --once /uav1/errors mrs_msgs/msg/ErrorgraphElement "{
  stamp: {sec: 0, nanosec: 0},
  source_node: {node: 'node1', component: 'comp1'},
  errors: [
    {stamp: {sec: 0, nanosec: 0}, type: 'waiting_for_node', waited_for_topic: '', waited_for_node: {node: 'node2', component: 'comp1'}},
    {stamp: {sec: 0, nanosec: 0}, type: 'icecream machine broke', waited_for_topic: '', waited_for_node: {node: '', component: ''}},
    {stamp: {sec: 0, nanosec: 0}, type: 'waiting_for_node', waited_for_topic: '', waited_for_node: {node: 'root1', component: 'comp1'}}
  ]
}"

ros2 topic pub --once /uav1/errors mrs_msgs/msg/ErrorgraphElement "{
  stamp: {sec: 0, nanosec: 0},
  source_node: {node: 'node2', component: 'comp1'},
  errors: [
    {stamp: {sec: 0, nanosec: 0}, type: 'waiting_for_node', waited_for_topic: '', waited_for_node: {node: 'node1', component: 'comp1'}},
    {stamp: {sec: 0, nanosec: 0}, type: 'waiting_for_topic', waited_for_topic: '/uav1/hw_api/gps_bestpo', waited_for_node: {node: '', component: ''}}
  ]
}"

ros2 topic pub --once /uav1/errors mrs_msgs/msg/ErrorgraphElement "{
  stamp: {sec: 0, nanosec: 0},
  source_node: {node: 'leaf2', component: 'comp1'},
  errors: [
    {stamp: {sec: 0, nanosec: 0}, type: 'waiting_for_node', waited_for_topic: '', waited_for_node: {node: 'root1', component: 'comp1'}}
  ]
}"
