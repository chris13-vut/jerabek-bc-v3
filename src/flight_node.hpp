#ifndef FLIGHT_NODE_HPP_
#define FLIGHT_NODE_HPP_

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geographic_msgs/msg/geo_pose_stamped.hpp" 
#include "mavros_msgs/msg/state.hpp"
#include "drone_interface.hpp"
#include "mission_manager.hpp"

class FlightNode : public rclcpp::Node {
public:
    FlightNode();
    void init();

private:
    double yaw_p_gain_{0.05};          
    double forward_p_gain_{0.8};       
    double desired_distance_{5.0};     
    double max_forward_speed_{2.0};    

    int flight_state_{0}; // 0=Vzlet, 1=Waypointy, 2=Sledovani, 3=Cekani
    rclcpp::Time last_target_time_;
    rclcpp::Time last_camera_msg_time_;
    MissionManager mission_manager_;

    void gps_callback(const sensor_msgs::msg::NavSatFix::SharedPtr msg);
    void state_callback(const mavros_msgs::msg::State::SharedPtr msg);
    void alt_callback(const std_msgs::msg::Float64::SharedPtr msg);
    void camera_callback(const geometry_msgs::msg::Point::SharedPtr msg);
    void pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
    void timer_callback();

    std::shared_ptr<DroneInterface> drone_;
    
    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_sub_;
    rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr alt_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr camera_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
    
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr vel_pub_;
    rclcpp::Publisher<geographic_msgs::msg::GeoPoseStamped>::SharedPtr global_pos_pub_; 

    rclcpp::TimerBase::SharedPtr timer_;

    double c_lat_{0}, c_lon_{0}, c_alt_{0}, c_rel_alt_{0}; 
    double target_altitude_amsl_{0.0};
    double current_yaw_{0.0}; 
    bool gps_ready_{false};
    bool target_detected_{false};
    double target_angle_{0.0};
    double target_distance_{0.0};
    
    mavros_msgs::msg::State current_state_;
};

#endif
