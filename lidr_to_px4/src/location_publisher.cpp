#include <ros/ros.h>

#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/TwistWithCovarianceStamped.h>
#include <nav_msgs/Odometry.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <cmath>
#include <string>

namespace
{

constexpr double kPi = 3.14159265358979323846;

bool isQuaternionValid(const geometry_msgs::Quaternion& q)
{
    if (std::isnan(q.x) || std::isnan(q.y) || std::isnan(q.z) || std::isnan(q.w) ||
        std::isinf(q.x) || std::isinf(q.y) || std::isinf(q.z) || std::isinf(q.w))
    {
        return false;
    }

    const double norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    return std::fabs(norm - 1.0) <= 0.05;
}

bool isPointValid(const geometry_msgs::Point& p)
{
    return !(std::isnan(p.x) || std::isnan(p.y) || std::isnan(p.z) ||
             std::isinf(p.x) || std::isinf(p.y) || std::isinf(p.z));
}

void quaternionToRPYDeg(const geometry_msgs::Quaternion& quat,
                        double& roll_deg,
                        double& pitch_deg,
                        double& yaw_deg)
{
    tf2::Quaternion q(quat.x, quat.y, quat.z, quat.w);
    tf2::Matrix3x3 m(q);

    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    m.getRPY(roll, pitch, yaw);

    roll_deg = roll * 180.0 / kPi;
    pitch_deg = pitch * 180.0 / kPi;
    yaw_deg = yaw * 180.0 / kPi;
}

class LocationBridge
{
public:
    LocationBridge()
        : nh_()
        , pnh_("~")
    {
        pnh_.param<std::string>("odom_topic", odom_topic_, "/Odometry");
        pnh_.param<std::string>("frame_id", frame_id_, "map");
        pnh_.param<std::string>("transform_mode", transform_mode_, "none");
        pnh_.param("publish_pose_cov", publish_pose_cov_, true);
        pnh_.param("publish_velocity", publish_velocity_, true);
        pnh_.param("warn_delay_sec", warn_delay_sec_, 0.20);

        vision_pose_pub_ =
            nh_.advertise<geometry_msgs::PoseStamped>("mavros/vision_pose/pose", 1);
        vision_pose_cov_pub_ =
            nh_.advertise<geometry_msgs::PoseWithCovarianceStamped>("mavros/vision_pose/pose_cov", 1);
        vision_speed_pub_ =
            nh_.advertise<geometry_msgs::TwistWithCovarianceStamped>("mavros/vision_speed/speed_twist_cov", 1);

        odom_sub_ = nh_.subscribe<nav_msgs::Odometry>(
            odom_topic_, 1, &LocationBridge::odomCallback, this, ros::TransportHints().tcpNoDelay());
        px4_pose_sub_ = nh_.subscribe<geometry_msgs::PoseStamped>(
            "mavros/local_position/pose", 1, &LocationBridge::px4PoseCallback, this,
            ros::TransportHints().tcpNoDelay());

        if (transform_mode_ != "none" && transform_mode_ != "flu_to_frd")
        {
            ROS_WARN("Unknown transform_mode '%s', using 'none'", transform_mode_.c_str());
            transform_mode_ = "none";
        }

        ROS_INFO("location_publisher started: odom_topic=%s, transform_mode=%s",
                 odom_topic_.c_str(), transform_mode_.c_str());
        ROS_INFO("Publishing pose to mavros/vision_pose/pose and covariance to mavros/vision_pose/pose_cov");
    }

private:
    void odomCallback(const nav_msgs::Odometry::ConstPtr& msg)
    {
        if (!msg || !isPointValid(msg->pose.pose.position) ||
            !isQuaternionValid(msg->pose.pose.orientation))
        {
            ROS_WARN_THROTTLE(1.0, "Invalid FAST-LIO odometry, dropping frame");
            return;
        }

        const ros::Time stamp =
            msg->header.stamp.isZero() ? ros::Time::now() : msg->header.stamp;
        const double input_delay = (ros::Time::now() - stamp).toSec();

        if (input_delay > warn_delay_sec_)
        {
            ROS_WARN_THROTTLE(1.0,
                              "FAST-LIO odometry is delayed by %.3f s before bridge publish",
                              input_delay);
        }

        geometry_msgs::Pose pose = msg->pose.pose;
        geometry_msgs::Twist twist = msg->twist.twist;
        transformPoseAndTwist(pose, twist);

        geometry_msgs::PoseStamped pose_msg;
        pose_msg.header.stamp = stamp;
        pose_msg.header.frame_id = frame_id_;
        pose_msg.pose = pose;
        vision_pose_pub_.publish(pose_msg);

        if (publish_pose_cov_)
        {
            geometry_msgs::PoseWithCovarianceStamped pose_cov_msg;
            pose_cov_msg.header = pose_msg.header;
            pose_cov_msg.pose.pose = pose;
            pose_cov_msg.pose.covariance = msg->pose.covariance;
            vision_pose_cov_pub_.publish(pose_cov_msg);
        }

        if (publish_velocity_)
        {
            geometry_msgs::TwistWithCovarianceStamped speed_msg;
            speed_msg.header = pose_msg.header;
            speed_msg.twist.twist = twist;
            speed_msg.twist.covariance = msg->twist.covariance;
            vision_speed_pub_.publish(speed_msg);
        }

        double slam_roll = 0.0;
        double slam_pitch = 0.0;
        double slam_yaw = 0.0;
        quaternionToRPYDeg(pose.orientation, slam_roll, slam_pitch, slam_yaw);

        ROS_INFO_THROTTLE(1.0,
                          "SLAM->PX4 delay=%.3fs pos[%.3f %.3f %.3f] yaw=%.2f | PX4 pos[%.3f %.3f %.3f] yaw=%.2f",
                          input_delay,
                          pose.position.x,
                          pose.position.y,
                          pose.position.z,
                          slam_yaw,
                          px4_local_pose_.pose.position.x,
                          px4_local_pose_.pose.position.y,
                          px4_local_pose_.pose.position.z,
                          px4_yaw_deg_);
    }

    void px4PoseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg)
    {
        if (!msg || !isQuaternionValid(msg->pose.orientation))
        {
            return;
        }

        px4_local_pose_ = *msg;
        double roll = 0.0;
        double pitch = 0.0;
        quaternionToRPYDeg(msg->pose.orientation, roll, pitch, px4_yaw_deg_);
    }

    void transformPoseAndTwist(geometry_msgs::Pose& pose, geometry_msgs::Twist& twist) const
    {
        if (transform_mode_ == "none")
        {
            return;
        }

        // Legacy behavior from the previous bridge. Use only if testing shows the
        // FAST-LIO frame must be converted before publishing into MAVROS.
        if (transform_mode_ == "flu_to_frd")
        {
            pose.position.y = -pose.position.y;
            pose.position.z = -pose.position.z;

            pose.orientation.y = -pose.orientation.y;
            pose.orientation.z = -pose.orientation.z;

            twist.linear.y = -twist.linear.y;
            twist.linear.z = -twist.linear.z;
            twist.angular.y = -twist.angular.y;
            twist.angular.z = -twist.angular.z;
        }
    }

    ros::NodeHandle nh_;
    ros::NodeHandle pnh_;
    ros::Subscriber odom_sub_;
    ros::Subscriber px4_pose_sub_;
    ros::Publisher vision_pose_pub_;
    ros::Publisher vision_pose_cov_pub_;
    ros::Publisher vision_speed_pub_;

    std::string odom_topic_;
    std::string frame_id_;
    std::string transform_mode_;
    bool publish_pose_cov_ = true;
    bool publish_velocity_ = true;
    double warn_delay_sec_ = 0.20;

    geometry_msgs::PoseStamped px4_local_pose_;
    double px4_yaw_deg_ = 0.0;
};

}  // namespace

int main(int argc, char** argv)
{
    ros::init(argc, argv, "vision_pose_node");
    LocationBridge bridge;
    ros::spin();
    return 0;
}
