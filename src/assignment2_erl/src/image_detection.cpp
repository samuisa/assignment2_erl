/**
 * @file image_detection.cpp
 * @brief Forwards detected ArUco marker IDs to the PlanSys2 action executors.
 *
 * Search is performed at a waypoint, so this node does not filter by marker ID.
 * The marker ID is forwarded with the source image header on /aruco_info.
 */
#include <chrono>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <aruco_opencv_msgs/msg/aruco_detection.hpp>
#include "assignment_msg/msg/aruco_info.hpp"

namespace assignment2_erl
{
    /**
     * @class DetectionManager
     * @brief ROS 2 node that forwards tracker detections to /aruco_info.
     *
     * Subscribes to /aruco_detections and publishes /aruco_info.
     * Publishes: /aruco_info.
     */
    class DetectionManager : public rclcpp::Node
    {
    public:
        /**
         * @brief Reads the parameters, creates subscribers/publisher and a watchdog
         *        that warns if the tracker stops publishing.
         * @param options Node options (needed to load the node as a component).
         */
        explicit DetectionManager(const rclcpp::NodeOptions &options) : Node("detection_node", options)
        {
            aruco_sub_ = create_subscription<aruco_opencv_msgs::msg::ArucoDetection>(
                "/aruco_detections", 10,
                [this](const aruco_opencv_msgs::msg::ArucoDetection::ConstSharedPtr msg) { aruco_cb(msg); });

            pub_ = create_publisher<assignment_msg::msg::ArucoInfo>("/aruco_info", 10);

            last_det_ = now();
            watchdog_ = create_wall_timer(std::chrono::seconds(1), [this]() {
                const double age = (now() - last_det_).seconds();
                if (age > 3.0)
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                         "No message on %s for %.1f s: check that the ArUco tracker and camera are running",
                                         aruco_sub_->get_topic_name(), age);
            });
        }

    private:
        rclcpp::Time last_det_;                                                  ///< Time of the last detection message (used by the watchdog)
        rclcpp::TimerBase::SharedPtr watchdog_;
        rclcpp::Subscription<aruco_opencv_msgs::msg::ArucoDetection>::SharedPtr aruco_sub_;
        rclcpp::Publisher<assignment_msg::msg::ArucoInfo>::SharedPtr pub_;

        /**
         * @brief Publishes the IDs of detected markers with positive camera depth.
         * @param msg List of the markers detected in the current image, with their 3D pose.
         */
        void aruco_cb(const aruco_opencv_msgs::msg::ArucoDetection::ConstSharedPtr msg)
        {
            last_det_ = now();

            for (const auto & marker : msg->markers)
            {
                if (marker.pose.position.z <= 0.0) {
                    continue;
                }

                assignment_msg::msg::ArucoInfo info;
                info.header = msg->header;
                info.marker_id = marker.marker_id;
                pub_->publish(info);

                RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
                                     "Detected marker %d", marker.marker_id);
                break;
            }
        }
    };
} // namespace assignment2_erl
RCLCPP_COMPONENTS_REGISTER_NODE(assignment2_erl::DetectionManager)
