cmake_minimum_required(VERSION 3.8)
project(swarm_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Task.msg"
  "msg/Bid.msg"
  "msg/AgentStamp.msg"
  "msg/CBBAMessage.msg"
  "msg/RobotState.msg"
  "msg/TaskResult.msg"
  "msg/FireDetection.msg"
  "msg/TaskAssignment.msg"
  "msg/TaskAssignments.msg"
  "msg/TaskOrphaned.msg"
  "msg/Detection.msg"
  "msg/TaskProgress.msg"
  "msg/StepGate.msg"
  "msg/Teammate.msg"
  "msg/Teammates.msg"
  "msg/IncidentUpdate.msg"
  "msg/IncidentState.msg"
  "msg/FallbackRequest.msg"
  "msg/ApprovalState.msg"
  "msg/TaskReport.msg"
  "msg/IncidentEvidence.msg"
  "msg/PlannedRole.msg"
  "msg/EventIncident.msg"
  "msg/VlmRequest.msg"
  "msg/VlmResult.msg"
  "msg/AgentPresence.msg"
  "msg/AgentPresences.msg"
  "srv/ManualOverride.srv"
  "srv/InjectTask.srv"
  "srv/ApproveTask.srv"
  "srv/ExpandIncident.srv"
  "srv/ResolveIncident.srv"
  "srv/ValidateTaskSpec.srv"
  "srv/RestoreCapability.srv"
  "action/ExecuteStep.action"
  DEPENDENCIES builtin_interfaces std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
