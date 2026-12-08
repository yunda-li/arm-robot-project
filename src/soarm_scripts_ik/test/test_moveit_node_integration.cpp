#include <memory>
#include <chrono>

#include "gtest/gtest.h"
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose.h"
#include "src/moveit_test.cpp"

using geometry_msgs::msg::Pose;
using namespace std::chrono_literals;

class NodeIntegrationTest : public ::testing::Test
{
    protected:
        static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
        static void TearDownTestSuite() {rclcpp::shutdown();}
};
    
TEST_F(NodeIntegrationTest, PublishOutputWithInput){
    auto node_under_test = std::make_shared<soarm_scripts_ik::PickPlaceIK>(rclcpp::NodeOptions());
    auto dummy_node = std::make_shared<rclcpp::Node>("dummy_node");

    Pose received;
    bool got_msg = false;
    auto sub = dummy_node->create_subscription<Pose>("output_topic", 10, [&](const Pose::SharedPtr msg){received = *msg; got_msg = true;});
    auto pub = dummy_node->create_publisher<Pose>("input_topic", 10);

    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(node_under_test);
    exec.add_node(dummy_node);

    auto deadline = std::chrono::steady_clock::now() + 5s;
    while (pub->get_subscription_count() == 0 && std::chrono::steady_clock::now() < deadline){
        exec.spin_some();
    }

    ASSERT_GT(pub->get_subscription_count(), 0);

    Pose input;
    input.position.x = 1.0;
    pub->publish(input);

    deadline = std::chrono::steady_clock::now() + 5s;
    while (!got_msg && std::chrono::steady_clock::now() < deadline) {
        exec.spin_some(10ms);
    }

    ASSERT_TRUE(got_msg) << "Timed out waiting for output";
    EXPECT_DOUBLE_EQ(received.position.x, 1.0);




}