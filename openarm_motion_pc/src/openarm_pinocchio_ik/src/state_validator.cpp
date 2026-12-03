// Execution preflight must not call back into the MoveGroup action's mutually
// exclusive callback group while Plan & Execute is waiting for our controller.
// Keep the same MoveIt collision model/ACM/world in an independent scene monitor.
#include <rclcpp/rclcpp.hpp>
#include <moveit/planning_scene_monitor/planning_scene_monitor.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_state/conversions.h>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <moveit_msgs/srv/get_state_validity.hpp>
#include <chrono>

int main(int argc,char** argv) {
  using namespace std::chrono_literals;
  rclcpp::init(argc,argv);
  auto node=std::make_shared<rclcpp::Node>("openarm_state_validator",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  try {
    auto loader=std::make_shared<robot_model_loader::RobotModelLoader>(node,"robot_description",false);
    auto monitor=std::make_shared<planning_scene_monitor::PlanningSceneMonitor>(node,loader,"OpenArm execution preflight");
    if(!monitor->getPlanningScene())throw std::runtime_error("Collision model unavailable");
    monitor->startSceneMonitor("/monitored_planning_scene");
    auto client=node->create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene");
    if(!client->wait_for_service(10s))throw std::runtime_error("Initial MoveIt scene service unavailable");
    auto request=std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
    request->components.components=1023;  // All defined PlanningSceneComponents.
    auto initial=client->async_send_request(request);
    if(rclcpp::spin_until_future_complete(node,initial,10s)!=rclcpp::FutureReturnCode::SUCCESS)
      throw std::runtime_error("Initial MoveIt scene synchronization timed out");
    {
      planning_scene_monitor::LockedPlanningSceneRW scene(monitor);
      if(!scene->usePlanningSceneMsg(initial.get()->scene))throw std::runtime_error("Invalid initial scene");
    }
    using Validity=moveit_msgs::srv::GetStateValidity;
    auto validator=[monitor,node](bool check_bounds) {
      return [monitor,node,check_bounds](Validity::Request::SharedPtr req, Validity::Response::SharedPtr res) {
        try {
          planning_scene_monitor::LockedPlanningSceneRO scene(monitor);
          moveit::core::RobotState state(scene->getCurrentState());
          if(!moveit::core::robotStateMsgToRobotState(req->robot_state,state))return;
          state.update();
          if(!req->group_name.empty() && !state.getRobotModel()->hasJointModelGroup(req->group_name))return;
          collision_detection::CollisionRequest check;collision_detection::CollisionResult collisions;
          check.group_name=req->group_name;check.contacts=true;check.max_contacts=10;check.max_contacts_per_pair=1;
          scene->checkCollision(check,collisions,state);
          res->valid=(!check_bounds || state.satisfiesBounds(.002)) && !collisions.collision &&
                     scene->isStateFeasible(state) && scene->isStateConstrained(state,req->constraints);
          for(const auto& pair:collisions.contacts) for(const auto& contact:pair.second) {
            moveit_msgs::msg::ContactInformation item;
            item.header.frame_id=scene->getPlanningFrame();item.header.stamp=node->now();
            item.contact_body_1=contact.body_name_1;item.contact_body_2=contact.body_name_2;
            item.body_type_1=static_cast<unsigned>(contact.body_type_1);item.body_type_2=static_cast<unsigned>(contact.body_type_2);
            item.position.x=contact.pos.x();item.position.y=contact.pos.y();item.position.z=contact.pos.z();
            item.normal.x=contact.normal.x();item.normal.y=contact.normal.y();item.normal.z=contact.normal.z();item.depth=contact.depth;
            res->contacts.push_back(item);
          }
        } catch(const std::exception& error) {
          res->valid=false;RCLCPP_ERROR(node->get_logger(),"State validation failed: %s",error.what());
        }
      };
    };
    auto service=node->create_service<Validity>("/openarm/check_state_validity",validator(true));
    // Both executors certify active-joint bounds over the entire polynomial.
    // This service checks the full robot geometry, including inactive joints
    // at their unmodified measured positions and the approach from outside.
    auto trajectory_service=node->create_service<Validity>("/openarm/check_trajectory_state",validator(false));
    RCLCPP_INFO(node->get_logger(),"Independent collision preflight ready; full MoveIt scene synchronized");
    rclcpp::spin(node);
    monitor->stopSceneMonitor();
  } catch(const std::exception& error) {
    RCLCPP_FATAL(node->get_logger(),"%s",error.what());rclcpp::shutdown();return 1;
  }
  if(rclcpp::ok())rclcpp::shutdown();
  return 0;
}
