#include <string>
#include <vector>
#include <fstream>
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "yaml-cpp/yaml.h"

// 웨이포인트 데이터를 저장하기 위한 구조체
struct Waypoint {
    std::string id;
    double x;
    double y;
};

class WaypointNavigator : public rclcpp::Node
{
public:
    using NavigateToPose = nav2_msgs::action::NavigateToPose;
    using GoalHandleNavigateToPose = rclcpp_action::ClientGoalHandle<NavigateToPose>;

    WaypointNavigator() : Node("waypoint_navigator"), current_waypoint_index_(0)
    {
        this->declare_parameter<std::string>("waypoint_file", "default.yaml");
        std::string waypoint_file = this->get_parameter("waypoint_file").as_string();

        RCLCPP_INFO(this->get_logger(), "Waypoint Navigator 노드 시작");

        load_waypoints(waypoint_file);

        this->action_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");

        send_next_goal();
    }

private:
    void load_waypoints(const std::string& file_path)
    {
        try {
            YAML::Node waypoints_yaml = YAML::LoadFile(file_path);
            const YAML::Node& waypoints_node = waypoints_yaml["waypoints"];

            for (const auto& node : waypoints_node) {
                Waypoint wp;
                wp.id = node["id"].as<std::string>();
                wp.x = node["position"]["x"].as<double>();
                wp.y = node["position"]["y"].as<double>();
                waypoints_.push_back(wp);
            }
            RCLCPP_INFO(this->get_logger(), "%zu개의 웨이포인트를 로드했습니다: %s", waypoints_.size(), file_path.c_str());
        } catch (const YAML::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "웨이포인트 로딩 중 오류 발생: %s", e.what());
        }
    }

    void send_next_goal()
    {
        if (current_waypoint_index_ >= waypoints_.size()) {
            RCLCPP_INFO(this->get_logger(), "모든 웨이포인트를 완료했습니다!");
            return;
        }

        auto goal_msg = NavigateToPose::Goal();
        goal_msg.pose.header.frame_id = "map";
        goal_msg.pose.header.stamp = this->get_clock()->now();
        
        const auto& current_waypoint = waypoints_[current_waypoint_index_];
        goal_msg.pose.pose.position.x = current_waypoint.x;
        goal_msg.pose.pose.position.y = current_waypoint.y;
        goal_msg.pose.pose.orientation.w = 1.0;

        RCLCPP_INFO(this->get_logger(), "다음 목표 전송: %s (x: %.2f, y: %.2f)", 
            current_waypoint.id.c_str(), current_waypoint.x, current_waypoint.y);

        if (!this->action_client_->wait_for_action_server(std::chrono::seconds(5))) {
            RCLCPP_ERROR(this->get_logger(), "Nav2 액션 서버를 사용할 수 없습니다.");
            return;
        }

        auto send_goal_options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
        send_goal_options.goal_response_callback = std::bind(&WaypointNavigator::goal_response_callback, this, std::placeholders::_1);
        send_goal_options.result_callback = std::bind(&WaypointNavigator::result_callback, this, std::placeholders::_1);
        this->action_client_->async_send_goal(goal_msg, send_goal_options);
    }

    void goal_response_callback(const GoalHandleNavigateToPose::SharedPtr& goal_handle)
    {
        if (!goal_handle) {
            RCLCPP_ERROR(this->get_logger(), "목표가 거부되었습니다.");
        } else {
            RCLCPP_INFO(this->get_logger(), "목표가 수락되었습니다.");
        }
    }

    void result_callback(const GoalHandleNavigateToPose::WrappedResult& result)
    {
        switch (result.code) {
            case rclcpp_action::ResultCode::SUCCEEDED:
                RCLCPP_INFO(this->get_logger(), "목표 지점에 도달했습니다.");
                current_waypoint_index_++;
                send_next_goal(); // 다음 목표 전송
                break;
            case rclcpp_action::ResultCode::ABORTED:
                RCLCPP_ERROR(this->get_logger(), "목표가 중단되었습니다.");
                break;
            case rclcpp_action::ResultCode::CANCELED:
                RCLCPP_ERROR(this->get_logger(), "목표가 취소되었습니다.");
                break;
            default:
                RCLCPP_ERROR(this->get_logger(), "알 수 없는 결과 코드");
                break;
        }
    }

    rclcpp_action::Client<NavigateToPose>::SharedPtr action_client_;
    std::vector<Waypoint> waypoints_;
    size_t current_waypoint_index_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<WaypointNavigator>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}