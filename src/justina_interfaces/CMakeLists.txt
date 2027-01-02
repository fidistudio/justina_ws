cmake_minimum_required(VERSION 3.20)
project(justina_interfaces LANGUAGES C CXX)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(vision_msgs REQUIRED)

# Listed by hand, as rosidl expects: a new file is a change of contract.
set(msg_files
  "msg/Arm.msg"
  "msg/ArmStatus.msg"
  "msg/Attention.msg"
  "msg/Detection.msg"
  "msg/ExecutiveStatus.msg"
  "msg/Garment.msg"
  "msg/Keypoint3D.msg"
  "msg/KnowledgeChanged.msg"
  "msg/ListenState.msg"
  "msg/ManipulationOutcome.msg"
  "msg/ManipulationStatus.msg"
  "msg/NamedPoint.msg"
  "msg/ObjectSighting.msg"
  "msg/ParamPatch.msg"
  "msg/Person.msg"
  "msg/PersonArray.msg"
  "msg/PlannedTask.msg"
  "msg/Said.msg"
  "msg/VocabularyEntry.msg"
)

set(srv_files
  "srv/CompareObjects.srv"
  "srv/ComputeBasePlacement.srv"
  "srv/GetCapabilities.srv"
  "srv/GetDestination.srv"
  "srv/GetFacts.srv"
  "srv/GetVocabulary.srv"
  "srv/MatchPerson.srv"
  "srv/QueryObjects.srv"
  "srv/RememberPerson.srv"
  "srv/Resolve.srv"
  "srv/SearchPlan.srv"
  "srv/UpdateObject.srv"
)

set(action_files
  "action/AdjustBase.action"
  "action/AskImage.action"
  "action/DetectObjects.action"
  "action/DetectSound.action"
  "action/FoldCloth.action"
  "action/FollowPerson.action"
  "action/Gaze.action"
  "action/Handover.action"
  "action/Interpret.action"
  "action/Listen.action"
  "action/MoveToNamedPose.action"
  "action/OperateArticulated.action"
  "action/PerceiveCloth.action"
  "action/PerceivePeople.action"
  "action/PerceivePlacement.action"
  "action/Pick.action"
  "action/Place.action"
  "action/Pour.action"
  "action/RunMission.action"
  "action/Say.action"
  "action/SpreadCloth.action"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  ${srv_files}
  ${action_files}
  DEPENDENCIES
    builtin_interfaces
    diagnostic_msgs
    geometry_msgs
    sensor_msgs
    std_msgs
    vision_msgs
)
ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
