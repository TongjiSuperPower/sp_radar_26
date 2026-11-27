#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

class PointcloudDebugger : public rclcpp::Node
{
public:
    PointcloudDebugger()
        : Node("pointcloud_debugger")
    {
        // 转发 filter 输出的车点云
        filtered_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/livox/filtered_lidar", 10,
            std::bind(&PointcloudDebugger::filtered_callback, this, std::placeholders::_1));

        // 转发 cluster 输出的车簇中心
        clustered_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/livox/clustered_lidar", 10,
            std::bind(&PointcloudDebugger::clustered_callback, this, std::placeholders::_1));

        pub_filtered_cars_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/debug/filtered_cars", 10);
        pub_clustered_cars_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/debug/clustered_cars", 10);

        RCLCPP_INFO(this->get_logger(), "pointcloud_debugger start");
    }

private:
    void filtered_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        pub_filtered_cars_->publish(*msg);
    }

    void clustered_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        pub_clustered_cars_->publish(*msg);
    }

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr filtered_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr clustered_sub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_filtered_cars_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_clustered_cars_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PointcloudDebugger>());
    rclcpp::shutdown();
    return 0;
}
