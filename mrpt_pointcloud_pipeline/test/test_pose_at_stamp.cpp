/* +------------------------------------------------------------------------+
   |                             mrpt_navigation                            |
   |                                                                        |
   | Copyright (c) 2014-2026, Individual contributors, see commit authors   |
   | See: https://github.com/mrpt-ros-pkg/mrpt_navigation                   |
   | All rights reserved. Released under BSD 3-Clause license. See LICENSE  |
   +------------------------------------------------------------------------+ */

#include <gtest/gtest.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/ros2bridge/point_cloud2.h>
#include <mrpt_pointcloud_pipeline/mrpt_pointcloud_pipeline_node.h>

#include <chrono>
#include <cmath>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/transform_broadcaster.hpp>

namespace
{
const std::string kCloudTopic = "/test_pose_at_stamp/cloud";
const std::string kOutputTopic = "/test_pose_at_stamp/local_map";

geometry_msgs::msg::TransformStamped odom_to_robot(
	const rclcpp::Time& t, double x, double y, double yaw)
{
	geometry_msgs::msg::TransformStamped tf;
	tf.header.stamp = t;
	tf.header.frame_id = "odom";
	tf.child_frame_id = "base_link";
	tf.transform.translation.x = x;
	tf.transform.translation.y = y;
	tf.transform.rotation.z = std::sin(0.5 * yaw);
	tf.transform.rotation.w = std::cos(0.5 * yaw);
	return tf;
}

void spin_for(rclcpp::Executor& ex, std::chrono::milliseconds d)
{
	const auto end = std::chrono::steady_clock::now() + d;
	while (std::chrono::steady_clock::now() < end)
	{
		ex.spin_some(std::chrono::milliseconds(10));
	}
}
}  // namespace

// Clouds sensed while the robot turns must each be placed with the pose at
// their timestamp, not with the latest one.
TEST(PointCloudPipeline, UsesRobotPoseAtSensorStamp)
{
	rclcpp::NodeOptions opts;
	opts.parameter_overrides({
		{"pipeline_yaml_file", std::string(TEST_PIPELINE_YAML)},
		{"source_topics_2d_scans", std::string("")},
		{"source_topics_pointclouds", kCloudTopic},
		{"filter_output_layer_name", std::string("output")},
		{"topic_local_map_pointcloud", kOutputTopic},
		{"time_window", 5.0},
		{"publish_period", 0.05},
	});
	auto pipeline = std::make_shared<LocalObstaclesNode>(opts);
	auto helper = std::make_shared<rclcpp::Node>("test_pose_at_stamp_helper");

	std::optional<mrpt::maps::CSimplePointsMap> output;
	auto sub = helper->create_subscription<sensor_msgs::msg::PointCloud2>(
		kOutputTopic, 10,
		[&output](const sensor_msgs::msg::PointCloud2::SharedPtr msg)
		{
			mrpt::maps::CSimplePointsMap m;
			// Wait for the map with both observations:
			if (mrpt::ros2bridge::fromROS(*msg, m) && m.size() == 2)
			{
				output = m;
			}
		});
	auto pub = helper->create_publisher<sensor_msgs::msg::PointCloud2>(kCloudTopic, 10);
	tf2_ros::TransformBroadcaster tf_pub(*helper);

	rclcpp::executors::SingleThreadedExecutor ex;
	ex.add_node(pipeline);
	ex.add_node(helper);

	// The robot turns 90 deg in place between t0 and t1:
	const rclcpp::Time t1 = helper->now();
	const rclcpp::Time t0 = t1 - rclcpp::Duration::from_seconds(0.5);
	tf_pub.sendTransform({odom_to_robot(t0, 0, 0, 0), odom_to_robot(t1, 0, 0, M_PI / 2)});
	spin_for(ex, std::chrono::milliseconds(300));

	const auto publish_point = [&](const rclcpp::Time& t, float x, float y)
	{
		mrpt::maps::CSimplePointsMap pts;
		pts.insertPoint(x, y, 0.5f);
		std_msgs::msg::Header h;
		h.stamp = t;
		h.frame_id = "base_link";
		sensor_msgs::msg::PointCloud2 msg;
		ASSERT_TRUE(mrpt::ros2bridge::toROS(pts, h, msg));
		pub->publish(msg);
		spin_for(ex, std::chrono::milliseconds(100));
	};
	// An obstacle 3 m ahead sensed at t0, and another one 2 m ahead at t1:
	publish_point(t0, 3.0f, 0.0f);
	publish_point(t1, 2.0f, 0.0f);

	const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
	while (!output && std::chrono::steady_clock::now() < end)
	{
		ex.spin_some(std::chrono::milliseconds(10));
	}
	ASSERT_TRUE(output.has_value());

	// Relative to the pose at t1 (facing +Y), the first one is on the right:
	bool foundFirst = false;
	bool foundSecond = false;
	for (size_t i = 0; i < output->size(); i++)
	{
		float x = 0;
		float y = 0;
		float z = 0;
		output->getPoint(i, x, y, z);
		foundFirst = foundFirst || (std::abs(x) < 0.05 && std::abs(y + 3.0) < 0.05);
		foundSecond = foundSecond || (std::abs(x - 2.0) < 0.05 && std::abs(y) < 0.05);
	}
	EXPECT_TRUE(foundFirst);
	EXPECT_TRUE(foundSecond);
}

// The odometry for the time of a cloud may arrive after the cloud itself: the
// cloud must wait for it instead of being placed with an older pose.
TEST(PointCloudPipeline, WaitsForLateRobotPose)
{
	rclcpp::NodeOptions opts;
	opts.parameter_overrides({
		{"pipeline_yaml_file", std::string(TEST_PIPELINE_YAML)},
		{"source_topics_2d_scans", std::string("")},
		{"source_topics_pointclouds", kCloudTopic},
		{"filter_output_layer_name", std::string("output")},
		{"topic_local_map_pointcloud", kOutputTopic},
		{"time_window", 5.0},
		{"publish_period", 0.05},
		{"one_observation_per_topic", true},
	});
	auto pipeline = std::make_shared<LocalObstaclesNode>(opts);
	auto helper = std::make_shared<rclcpp::Node>("test_late_pose_helper");

	std::optional<mrpt::maps::CSimplePointsMap> output;
	auto sub = helper->create_subscription<sensor_msgs::msg::PointCloud2>(
		kOutputTopic, 10,
		[&output](const sensor_msgs::msg::PointCloud2::SharedPtr msg)
		{
			mrpt::maps::CSimplePointsMap m;
			if (mrpt::ros2bridge::fromROS(*msg, m) && m.size() > 0)
			{
				output = m;
			}
		});
	auto pub = helper->create_publisher<sensor_msgs::msg::PointCloud2>(kCloudTopic, 10);
	tf2_ros::TransformBroadcaster tf_pub(*helper);

	rclcpp::executors::SingleThreadedExecutor ex;
	ex.add_node(pipeline);
	ex.add_node(helper);

	// Only the pose at t0 is known when the cloud sensed at t1 arrives:
	const rclcpp::Time t1 = helper->now();
	const rclcpp::Time t0 = t1 - rclcpp::Duration::from_seconds(0.5);
	tf_pub.sendTransform(odom_to_robot(t0, 0, 0, 0));
	spin_for(ex, std::chrono::milliseconds(300));

	mrpt::maps::CSimplePointsMap pts;
	pts.insertPoint(3.0f, 0.0f, 0.5f);
	std_msgs::msg::Header h;
	h.stamp = t1;
	h.frame_id = "base_link";
	sensor_msgs::msg::PointCloud2 msg;
	ASSERT_TRUE(mrpt::ros2bridge::toROS(pts, h, msg));
	pub->publish(msg);
	spin_for(ex, std::chrono::milliseconds(100));

	// The robot turned 90 deg in place by t1:
	tf_pub.sendTransform(odom_to_robot(t1, 0, 0, M_PI / 2));

	// Check the local maps built once that pose is known:
	spin_for(ex, std::chrono::milliseconds(100));
	output.reset();
	spin_for(ex, std::chrono::milliseconds(500));
	ASSERT_TRUE(output.has_value());

	// The only observation is the latest one: still 3 m ahead.
	ASSERT_EQ(output->size(), 1u);
	float x = 0;
	float y = 0;
	float z = 0;
	output->getPoint(0, x, y, z);
	EXPECT_NEAR(x, 3.0, 0.05);
	EXPECT_NEAR(y, 0.0, 0.05);
}

// An observation whose robot pose never arrives is dropped, not misplaced.
TEST(PointCloudPipeline, DropsObservationWithoutRobotPose)
{
	rclcpp::NodeOptions opts;
	opts.parameter_overrides({
		{"pipeline_yaml_file", std::string(TEST_PIPELINE_YAML)},
		{"source_topics_2d_scans", std::string("")},
		{"source_topics_pointclouds", kCloudTopic},
		{"filter_output_layer_name", std::string("output")},
		{"topic_local_map_pointcloud", kOutputTopic},
		{"time_window", 5.0},
		{"publish_period", 0.05},
		{"tf_max_wait", 0.3},
	});
	auto pipeline = std::make_shared<LocalObstaclesNode>(opts);
	auto helper = std::make_shared<rclcpp::Node>("test_drop_helper");

	bool gotPoints = false;
	auto sub = helper->create_subscription<sensor_msgs::msg::PointCloud2>(
		kOutputTopic, 10,
		[&gotPoints](const sensor_msgs::msg::PointCloud2::SharedPtr msg)
		{
			mrpt::maps::CSimplePointsMap m;
			if (mrpt::ros2bridge::fromROS(*msg, m) && m.size() > 0)
			{
				gotPoints = true;
			}
		});
	auto pub = helper->create_publisher<sensor_msgs::msg::PointCloud2>(kCloudTopic, 10);
	tf2_ros::TransformBroadcaster tf_pub(*helper);

	rclcpp::executors::SingleThreadedExecutor ex;
	ex.add_node(pipeline);
	ex.add_node(helper);

	// The odometry stops at t0, and a cloud sensed later arrives:
	const rclcpp::Time t1 = helper->now();
	const rclcpp::Time t0 = t1 - rclcpp::Duration::from_seconds(1.0);
	tf_pub.sendTransform(odom_to_robot(t0, 0, 0, 0));
	spin_for(ex, std::chrono::milliseconds(300));

	mrpt::maps::CSimplePointsMap pts;
	pts.insertPoint(3.0f, 0.0f, 0.5f);
	std_msgs::msg::Header h;
	h.stamp = t1;
	h.frame_id = "base_link";
	sensor_msgs::msg::PointCloud2 msg;
	ASSERT_TRUE(mrpt::ros2bridge::toROS(pts, h, msg));
	pub->publish(msg);

	spin_for(ex, std::chrono::milliseconds(1000));
	EXPECT_FALSE(gotPoints);
}

// While newer observations wait for their robot pose, the latest one already
// placed keeps being published, so the local map does not go stale.
TEST(PointCloudPipeline, KeepsPlacedObservationWhileNewerOnesWait)
{
	rclcpp::NodeOptions opts;
	opts.parameter_overrides({
		{"pipeline_yaml_file", std::string(TEST_PIPELINE_YAML)},
		{"source_topics_2d_scans", std::string("")},
		{"source_topics_pointclouds", kCloudTopic},
		{"filter_output_layer_name", std::string("output")},
		{"topic_local_map_pointcloud", kOutputTopic},
		{"time_window", 0.2},
		{"publish_period", 0.05},
		{"one_observation_per_topic", true},
		{"tf_max_wait", 5.0},
	});
	auto pipeline = std::make_shared<LocalObstaclesNode>(opts);
	auto helper = std::make_shared<rclcpp::Node>("test_keep_placed_helper");

	std::optional<mrpt::maps::CSimplePointsMap> output;
	auto sub = helper->create_subscription<sensor_msgs::msg::PointCloud2>(
		kOutputTopic, 10,
		[&output](const sensor_msgs::msg::PointCloud2::SharedPtr msg)
		{
			mrpt::maps::CSimplePointsMap m;
			if (mrpt::ros2bridge::fromROS(*msg, m) && m.size() > 0)
			{
				output = m;
			}
		});
	auto pub = helper->create_publisher<sensor_msgs::msg::PointCloud2>(kCloudTopic, 10);
	tf2_ros::TransformBroadcaster tf_pub(*helper);

	rclcpp::executors::SingleThreadedExecutor ex;
	ex.add_node(pipeline);
	ex.add_node(helper);

	// The odometry is known up to t0 only:
	const rclcpp::Time t0 = helper->now() - rclcpp::Duration::from_seconds(1.0);
	tf_pub.sendTransform(odom_to_robot(t0, 0, 0, 0));
	spin_for(ex, std::chrono::milliseconds(300));

	const auto publish_point = [&](const rclcpp::Time& t, float x)
	{
		mrpt::maps::CSimplePointsMap pts;
		pts.insertPoint(x, 0.0f, 0.5f);
		std_msgs::msg::Header h;
		h.stamp = t;
		h.frame_id = "base_link";
		sensor_msgs::msg::PointCloud2 msg;
		ASSERT_TRUE(mrpt::ros2bridge::toROS(pts, h, msg));
		pub->publish(msg);
		spin_for(ex, std::chrono::milliseconds(100));
	};
	// One cloud placed at t0, then newer ones, beyond the time window, without a pose yet:
	publish_point(t0, 3.0f);
	publish_point(t0 + rclcpp::Duration::from_seconds(0.3), 2.0f);
	publish_point(t0 + rclcpp::Duration::from_seconds(0.6), 2.5f);

	output.reset();
	spin_for(ex, std::chrono::milliseconds(300));
	ASSERT_TRUE(output.has_value());
	ASSERT_EQ(output->size(), 1u);
	float x = 0;
	float y = 0;
	float z = 0;
	output->getPoint(0, x, y, z);
	EXPECT_NEAR(x, 3.0, 0.05);
}

// Each observation is merged into the accumulated layer exactly once, also
// when several of them build the same local map.
TEST(PointCloudPipeline, MergesEachObservationOnce)
{
	rclcpp::NodeOptions opts;
	opts.parameter_overrides({
		{"pipeline_yaml_file", std::string(TEST_PIPELINE_YAML)},
		{"source_topics_2d_scans", std::string("")},
		{"source_topics_pointclouds", kCloudTopic},
		// The layer before any decimation, which would hide duplicated points:
		{"filter_output_layer_name", std::string("accumulated_points")},
		{"topic_local_map_pointcloud", kOutputTopic},
		{"time_window", 5.0},
		{"publish_period", 0.05},
	});
	auto pipeline = std::make_shared<LocalObstaclesNode>(opts);
	auto helper = std::make_shared<rclcpp::Node>("test_merge_once_helper");

	std::optional<size_t> outputSize;
	auto sub = helper->create_subscription<sensor_msgs::msg::PointCloud2>(
		kOutputTopic, 10,
		[&outputSize](const sensor_msgs::msg::PointCloud2::SharedPtr msg)
		{
			mrpt::maps::CSimplePointsMap m;
			if (mrpt::ros2bridge::fromROS(*msg, m))
			{
				outputSize = m.size();
			}
		});
	auto pub = helper->create_publisher<sensor_msgs::msg::PointCloud2>(kCloudTopic, 10);
	tf2_ros::TransformBroadcaster tf_pub(*helper);

	rclcpp::executors::SingleThreadedExecutor ex;
	ex.add_node(pipeline);
	ex.add_node(helper);

	const rclcpp::Time t1 = helper->now();
	const rclcpp::Time t0 = t1 - rclcpp::Duration::from_seconds(0.5);
	tf_pub.sendTransform({odom_to_robot(t0, 0, 0, 0), odom_to_robot(t1, 0, 0, 0)});
	spin_for(ex, std::chrono::milliseconds(300));

	// One point per observation, outside the robot body box:
	for (const auto& [t, x] : {std::make_pair(t0, 3.0f), std::make_pair(t1, 4.0f)})
	{
		mrpt::maps::CSimplePointsMap pts;
		pts.insertPoint(x, 0.0f, 0.5f);
		std_msgs::msg::Header h;
		h.stamp = t;
		h.frame_id = "base_link";
		sensor_msgs::msg::PointCloud2 msg;
		ASSERT_TRUE(mrpt::ros2bridge::toROS(pts, h, msg));
		pub->publish(msg);
		spin_for(ex, std::chrono::milliseconds(100));
	}

	outputSize.reset();
	spin_for(ex, std::chrono::milliseconds(300));
	ASSERT_TRUE(outputSize.has_value());
	EXPECT_EQ(*outputSize, 2u);
}

int main(int argc, char** argv)
{
	testing::InitGoogleTest(&argc, argv);
	rclcpp::init(argc, argv);
	const int ret = RUN_ALL_TESTS();
	rclcpp::shutdown();
	return ret;
}

// When one of several sensors stops publishing, nothing must be published,
// so consumers checking the age of the output see the stall.
TEST(PointCloudPipeline, StopsPublishingOnStalledInput)
{
	const std::string topicA = kCloudTopic + "_a";
	const std::string topicB = kCloudTopic + "_b";
	rclcpp::NodeOptions opts;
	opts.parameter_overrides({
		{"pipeline_yaml_file", std::string(TEST_PIPELINE_YAML)},
		{"source_topics_2d_scans", std::string("")},
		{"source_topics_pointclouds", topicA + ", " + topicB},
		{"filter_output_layer_name", std::string("output")},
		{"topic_local_map_pointcloud", kOutputTopic},
		{"time_window", 0.2},
		{"publish_period", 0.05},
		{"one_observation_per_topic", true},
		{"max_input_age", 0.3},
	});
	auto pipeline = std::make_shared<LocalObstaclesNode>(opts);
	auto helper = std::make_shared<rclcpp::Node>("test_stalled_input_helper");

	int numOutputs = 0;
	auto sub = helper->create_subscription<sensor_msgs::msg::PointCloud2>(
		kOutputTopic, 10,
		[&numOutputs](const sensor_msgs::msg::PointCloud2::SharedPtr) { numOutputs++; });
	auto pubA = helper->create_publisher<sensor_msgs::msg::PointCloud2>(topicA, 10);
	auto pubB = helper->create_publisher<sensor_msgs::msg::PointCloud2>(topicB, 10);
	tf2_ros::TransformBroadcaster tf_pub(*helper);

	rclcpp::executors::SingleThreadedExecutor ex;
	ex.add_node(pipeline);
	ex.add_node(helper);

	const auto cloud_at = [](const rclcpp::Time& t)
	{
		mrpt::maps::CSimplePointsMap pts;
		pts.insertPoint(3.0f, 0.0f, 0.5f);
		std_msgs::msg::Header h;
		h.stamp = t;
		h.frame_id = "base_link";
		sensor_msgs::msg::PointCloud2 msg;
		mrpt::ros2bridge::toROS(pts, h, msg);
		return msg;
	};
	// Both sensors at 10 Hz, or only B, for the given time:
	const auto run = [&](bool withA, std::chrono::milliseconds d)
	{
		const auto end = std::chrono::steady_clock::now() + d;
		while (std::chrono::steady_clock::now() < end)
		{
			const rclcpp::Time t = helper->now();
			tf_pub.sendTransform(odom_to_robot(t, 0, 0, 0));
			spin_for(ex, std::chrono::milliseconds(10));
			if (withA)
			{
				pubA->publish(cloud_at(t));
			}
			pubB->publish(cloud_at(t));
			spin_for(ex, std::chrono::milliseconds(90));
		}
	};

	run(true, std::chrono::milliseconds(800));
	EXPECT_GT(numOutputs, 0);

	// Sensor A stalls: once its data are older than max_input_age, no output:
	run(false, std::chrono::milliseconds(700));
	numOutputs = 0;
	run(false, std::chrono::milliseconds(800));
	EXPECT_EQ(numOutputs, 0);

	// Back to normal:
	run(true, std::chrono::milliseconds(800));
	EXPECT_GT(numOutputs, 0);
}

// A new observation is published right away, not on the next timer period,
// and with republish_unchanged=false the same output is never sent again.
TEST(PointCloudPipeline, PublishesNewObservationsRightAway)
{
	rclcpp::NodeOptions opts;
	opts.parameter_overrides({
		{"pipeline_yaml_file", std::string(TEST_PIPELINE_YAML)},
		{"source_topics_2d_scans", std::string("")},
		{"source_topics_pointclouds", kCloudTopic},
		{"filter_output_layer_name", std::string("output")},
		{"topic_local_map_pointcloud", kOutputTopic},
		{"time_window", 5.0},
		// Much longer than the expected latency:
		{"publish_period", 2.0},
		{"one_observation_per_topic", true},
		{"republish_unchanged", false},
	});
	auto pipeline = std::make_shared<LocalObstaclesNode>(opts);
	auto helper = std::make_shared<rclcpp::Node>("test_right_away_helper");

	std::vector<std::chrono::steady_clock::time_point> outputs;
	auto sub = helper->create_subscription<sensor_msgs::msg::PointCloud2>(
		kOutputTopic, 10,
		[&outputs](const sensor_msgs::msg::PointCloud2::SharedPtr)
		{ outputs.push_back(std::chrono::steady_clock::now()); });
	auto pub = helper->create_publisher<sensor_msgs::msg::PointCloud2>(kCloudTopic, 10);
	tf2_ros::TransformBroadcaster tf_pub(*helper);

	rclcpp::executors::SingleThreadedExecutor ex;
	ex.add_node(pipeline);
	ex.add_node(helper);

	const auto publish_cloud = [&]()
	{
		const rclcpp::Time t = helper->now();
		tf_pub.sendTransform(odom_to_robot(t, 0, 0, 0));
		spin_for(ex, std::chrono::milliseconds(50));
		mrpt::maps::CSimplePointsMap pts;
		pts.insertPoint(3.0f, 0.0f, 0.5f);
		std_msgs::msg::Header h;
		h.stamp = t;
		h.frame_id = "base_link";
		sensor_msgs::msg::PointCloud2 msg;
		mrpt::ros2bridge::toROS(pts, h, msg);
		pub->publish(msg);
		return std::chrono::steady_clock::now();
	};

	for (int i = 0; i < 2; i++)
	{
		outputs.clear();
		const auto sent = publish_cloud();
		// Over a whole timer period: one output only, right after the input.
		spin_for(ex, std::chrono::milliseconds(2500));
		ASSERT_EQ(outputs.size(), 1u) << "iteration " << i;
		EXPECT_LT(std::chrono::duration<double>(outputs.front() - sent).count(), 0.3)
			<< "iteration " << i;
	}
}
