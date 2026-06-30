cmake_minimum_required(VERSION 3.8)
project(w_tf_monitor_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  msg/TfMonitorSummary.msg
  msg/TfStreamDiag.msg
  msg/TfLookupDiag.msg
  msg/SocketDiag.msg
  msg/TfAnomalyEvent.msg
  msg/TfMonitorReport.msg
  msg/TfProbeSample.msg
  DEPENDENCIES builtin_interfaces
)

ament_package()
