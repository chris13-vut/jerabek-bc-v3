#include "flight_node.hpp"
#include <cmath>
#include <algorithm>

using namespace std::chrono_literals;

FlightNode::FlightNode() : Node("global_flight_node") {
    auto sensor_qos = rclcpp::QoS(10).best_effort();
    
    gps_sub_ = this->create_subscription<sensor_msgs::msg::NavSatFix>(
        "/mavros/global_position/global", sensor_qos,
        std::bind(&FlightNode::gps_callback, this, std::placeholders::_1));

    state_sub_ = this->create_subscription<mavros_msgs::msg::State>(
        "/mavros/state", 10,
        std::bind(&FlightNode::state_callback, this, std::placeholders::_1));

    alt_sub_ = this->create_subscription<std_msgs::msg::Float64>(
        "/mavros/global_position/rel_alt", sensor_qos,
        std::bind(&FlightNode::alt_callback, this, std::placeholders::_1));

    camera_sub_ = this->create_subscription<geometry_msgs::msg::Point>(
        "/camera/target", 10,
        std::bind(&FlightNode::camera_callback, this, std::placeholders::_1));

    pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/mavros/local_position/pose", sensor_qos,
        std::bind(&FlightNode::pose_callback, this, std::placeholders::_1));

    vel_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(
        "/mavros/setpoint_velocity/cmd_vel", 10);

    global_pos_pub_ = this->create_publisher<geographic_msgs::msg::GeoPoseStamped>(
        "/mavros/setpoint_position/global", 10);

    timer_ = this->create_wall_timer(100ms, std::bind(&FlightNode::timer_callback, this));
    
    last_camera_msg_time_ = this->now();
    last_target_time_ = this->now();
}

void FlightNode::gps_callback(const sensor_msgs::msg::NavSatFix::SharedPtr msg) { 
    gps_ready_ = true; 
    c_lat_ = msg->latitude;
    c_lon_ = msg->longitude;
    c_alt_ = msg->altitude; 
}

void FlightNode::pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    double qx = msg->pose.orientation.x; double qy = msg->pose.orientation.y;
    double qz = msg->pose.orientation.z; double qw = msg->pose.orientation.w;
    current_yaw_ = std::atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz));
}

void FlightNode::camera_callback(const geometry_msgs::msg::Point::SharedPtr msg) {
    last_camera_msg_time_ = this->now();
    target_angle_ = msg->x;
    target_distance_ = msg->y;
    target_detected_ = (msg->z > 0.5);
}

void FlightNode::timer_callback() {
    if (!gps_ready_) return;

    if (current_state_.mode != "GUIDED") {
        drone_->set_mode("GUIDED"); return;
    } 
    if (!current_state_.armed) {
        drone_->arm(true); return;
    }

    if ((this->now() - last_camera_msg_time_).seconds() > 1.0) {
        target_detected_ = false;
    }

    // --- STAV 0: VZLET A GENEROVÁNÍ TRASY ---
    if (flight_state_ == 0) {
        static bool takeoff_initiated = false;
        if (!takeoff_initiated) {
            drone_->takeoff(15.0);
            takeoff_initiated = true;
            return;
        }
        if (c_rel_alt_ > 10.0) {
            flight_state_ = 1; 
            target_altitude_amsl_ = c_alt_; 
            
            double wp_offset = 0.0018; // Okruh cca 200x200 metru
            mission_manager_.add_waypoint(c_lat_ + wp_offset, c_lon_);
            mission_manager_.add_waypoint(c_lat_ + wp_offset, c_lon_ + wp_offset);
            mission_manager_.add_waypoint(c_lat_, c_lon_ + wp_offset);
            mission_manager_.add_waypoint(c_lat_, c_lon_);
            
            RCLCPP_INFO(this->get_logger(), "Vzlet dokoncen. Zacinam hlidkovat v okruhu 200x200 metru.");
        }
        return;
    }

    // --- LOGIKA PŘEPÍNÁNÍ STAVŮ ---
    if (target_detected_) {
        if (flight_state_ != 2) RCLCPP_INFO(this->get_logger(), "!!! CIL DETEKOVAN: Prerusuji let po WP a jdu sledovat !!!");
        flight_state_ = 2; 
        last_target_time_ = this->now();
    } else if (flight_state_ == 2) {
        RCLCPP_INFO(this->get_logger(), "!!! CIL ZTRACEN: Cekam na miste 10 sekund !!!");
        flight_state_ = 3; 
    }

    if (flight_state_ == 3) {
        double elapsed = (this->now() - last_target_time_).seconds();
        if (elapsed >= 10.0) {
            RCLCPP_INFO(this->get_logger(), "10s uplynulo. Vracim se k WP misi.");
            flight_state_ = 1; 
        }
    }

    // --- VÝKONNÁ ČÁST ---
    if (flight_state_ == 2) { 
        // Sledování člověka
        geometry_msgs::msg::TwistStamped vel_msg;
        vel_msg.header.stamp = this->now();
        vel_msg.header.frame_id = "map"; 

        vel_msg.twist.angular.z = -target_angle_ * yaw_p_gain_; 
        double distance_error = target_distance_ - desired_distance_;
        double forward_speed = std::clamp(distance_error * forward_p_gain_, -max_forward_speed_, max_forward_speed_);
        
        vel_msg.twist.linear.x = forward_speed * std::cos(current_yaw_);
        vel_msg.twist.linear.y = forward_speed * std::sin(current_yaw_);
        
        vel_pub_->publish(vel_msg);

    } else if (flight_state_ == 1) {
        // Let po Waypointech
        if (!mission_manager_.is_mission_finished()) {
            Waypoint wp = mission_manager_.get_current_target();
            size_t current_wp_num = mission_manager_.get_current_index() + 1;
            size_t total_wps = mission_manager_.get_total_waypoints();
            
            if (mission_manager_.is_at_destination(c_lat_, c_lon_, 2.0)) {
                RCLCPP_INFO(this->get_logger(), "WP %zu dosazen! Letim na dalsi.", current_wp_num);
                mission_manager_.next_waypoint();
            } else {
                geographic_msgs::msg::GeoPoseStamped pos_msg;
                pos_msg.header.stamp = this->now();
                pos_msg.header.frame_id = "map";
                
                pos_msg.pose.position.latitude = wp.lat;
                pos_msg.pose.position.longitude = wp.lon;
                pos_msg.pose.position.altitude = target_altitude_amsl_;
                
              
double bearing = mission_manager_.calculate_bearing(c_lat_, c_lon_, wp.lat, wp.lon);

// KOREKCE O 90 STUPŇŮ: Převod z kompasu (Sever=0) na ROS ENU (Východ=0)
double corrected_bearing = (M_PI / 2.0) - bearing; 

pos_msg.pose.orientation.x = 0.0;
pos_msg.pose.orientation.y = 0.0;
pos_msg.pose.orientation.z = std::sin(corrected_bearing / 2.0);
pos_msg.pose.orientation.w = std::cos(corrected_bearing / 2.0);

                global_pos_pub_->publish(pos_msg);

                double dist = mission_manager_.calculate_distance(c_lat_, c_lon_, wp.lat, wp.lon);
                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
                                     "Hlidkuji - Letim na WP %zu/%zu, zbyva: %.1f metru", 
                                     current_wp_num, total_wps, dist);
            }
        } else {
            RCLCPP_INFO(this->get_logger(), "--- Okruh 200x200m dokoncen! Zacinam hlidkovat znova od 1. bodu. ---");
            mission_manager_.reset();
        }
    } else if (flight_state_ == 3) {
        // Čekání po ztrátě cíle
        geometry_msgs::msg::TwistStamped vel_msg;
        vel_msg.header.stamp = this->now();
        vel_msg.twist.linear.x = 0; vel_msg.twist.linear.y = 0; vel_msg.twist.angular.z = 0;
        vel_pub_->publish(vel_msg);
        
        double elapsed = (this->now() - last_target_time_).seconds();
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
                             "Cekam, do navratu k WP zbyva: %.0fs", 10.0 - elapsed);
    }
}

void FlightNode::init() { drone_ = std::make_shared<DroneInterface>(shared_from_this()); }
void FlightNode::state_callback(const mavros_msgs::msg::State::SharedPtr msg) { current_state_ = *msg; }
void FlightNode::alt_callback(const std_msgs::msg::Float64::SharedPtr msg) { c_rel_alt_ = msg->data; }
