#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Header.h>
#include <geometry_msgs/PoseStamped.h>
#include <visualization_msgs/MarkerArray.h>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "mission_msgs/ObstacleArray.h"
#include "mission_msgs/Gate.h"

using Cloud = pcl::PointCloud<pcl::PointXYZ>;

class MissionPerception {
public:
  MissionPerception() : nh_("~") {
    nh_.param<std::string>("cloud_topic", cloud_topic_, "/cloud_registered");
    nh_.param<std::string>("expected_frame", expected_frame_, "world");
    nh_.param("voxel_leaf", voxel_leaf_, 0.08);
    nh_.param("cluster_tolerance", cluster_tol_, 0.15);
    nh_.param("min_cluster_size", min_cluster_, 15);
    nh_.param("max_cluster_size", max_cluster_, 2000);
    nh_.param("gate_x", gate_x_, 2.0);
    nh_.param("gate_slab", gate_slab_, 0.25);
    nh_.param("gate_min_width", gate_min_w_, 0.7);
    nh_.param("gate_max_width", gate_max_w_, 1.3);
    nh_.param("use_sor", use_sor_, true);

    pub_obs_ = nh_.advertise<mission_msgs::ObstacleArray>("/perception/obstacles", 1);
    pub_gate_ = nh_.advertise<mission_msgs::Gate>("/perception/gate", 1);
    pub_debug_ = nh_.advertise<sensor_msgs::PointCloud2>("/perception/debug/cloud", 1);
    pub_marker_ = nh_.advertise<visualization_msgs::MarkerArray>("/perception/markers", 1);
    sub_ = nh_.subscribe(cloud_topic_, 1, &MissionPerception::cloudCallback, this);

    ROS_INFO("mission_perception ready: cloud=%s frame=%s gate_x=%.2f",
             cloud_topic_.c_str(), expected_frame_.c_str(), gate_x_);
  }

private:
  void cloudCallback(const sensor_msgs::PointCloud2::ConstPtr& msg) {
    if (!expected_frame_.empty() && !msg->header.frame_id.empty() &&
        msg->header.frame_id != expected_frame_) {
      ROS_WARN_THROTTLE(5.0, "cloud frame '%s' != expected '%s'; crop is defined in %s",
                        msg->header.frame_id.c_str(), expected_frame_.c_str(),
                        expected_frame_.c_str());
    }

    Cloud::Ptr cloud(new Cloud);
    pcl::fromROSMsg(*msg, *cloud);
    if (cloud->empty()) {
      ROS_WARN_THROTTLE(5.0, "empty cloud on %s", cloud_topic_.c_str());
      return;
    }

    Cloud::Ptr filtered = preprocess(cloud);
    if (filtered->empty()) {
      ROS_WARN_THROTTLE(5.0, "empty after crop/voxel/SOR; check frame and crop");
      return;
    }
    publishDebug(filtered, msg->header);

    std::vector<mission_msgs::Obstacle> obstacles = detectObstacles(filtered);
    publishObstacles(obstacles, msg->header);

    mission_msgs::Gate gate;
    gate.valid = false;
    if (detectGate(filtered, static_cast<float>(gate_x_), gate)) {
      gate.header = msg->header;
      gate.pose.header = msg->header;
      pub_gate_.publish(gate);
    }

    publishMarkers(obstacles, gate, msg->header);
  }

  Cloud::Ptr preprocess(const Cloud::Ptr& in) {
    Cloud::Ptr cropped(new Cloud);
    pcl::CropBox<pcl::PointXYZ> crop;
    crop.setInputCloud(in);
    crop.setMin(Eigen::Vector4f(-9.6f, -7.8f, 0.15f, 1.0f));
    crop.setMax(Eigen::Vector4f(6.5f, -0.2f, 2.3f, 1.0f));
    crop.filter(*cropped);
    if (cropped->empty()) return cropped;

    Cloud::Ptr down(new Cloud);
    pcl::VoxelGrid<pcl::PointXYZ> vg;
    vg.setInputCloud(cropped);
    const float leaf = static_cast<float>(voxel_leaf_);
    vg.setLeafSize(leaf, leaf, leaf);
    vg.filter(*down);

    if (!use_sor_) return down;

    Cloud::Ptr out(new Cloud);
    pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
    sor.setInputCloud(down);
    sor.setMeanK(20);
    sor.setStddevMulThresh(1.0);
    sor.filter(*out);
    return out;
  }

  std::vector<mission_msgs::Obstacle> detectObstacles(const Cloud::Ptr& cloud) {
    std::vector<pcl::PointIndices> clusters;

    pcl::search::Search<pcl::PointXYZ>::Ptr tree(
        new pcl::search::KdTree<pcl::PointXYZ>);
    tree->setInputCloud(cloud);

    pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
    ec.setClusterTolerance(cluster_tol_);
    ec.setMinClusterSize(min_cluster_);
    ec.setMaxClusterSize(max_cluster_);
    ec.setSearchMethod(tree);
    ec.setInputCloud(cloud);
    ec.extract(clusters);

    std::vector<mission_msgs::Obstacle> out;
    for (const pcl::PointIndices& c : clusters) {
      float min_x = std::numeric_limits<float>::max();
      float min_y = std::numeric_limits<float>::max();
      float min_z = std::numeric_limits<float>::max();
      float max_x = -std::numeric_limits<float>::max();
      float max_y = -std::numeric_limits<float>::max();
      float max_z = -std::numeric_limits<float>::max();

      for (int idx : c.indices) {
        if (idx < 0 || idx >= static_cast<int>(cloud->size())) continue;
        const pcl::PointXYZ& p = cloud->points[idx];
        min_x = std::min(min_x, p.x);
        min_y = std::min(min_y, p.y);
        min_z = std::min(min_z, p.z);
        max_x = std::max(max_x, p.x);
        max_y = std::max(max_y, p.y);
        max_z = std::max(max_z, p.z);
      }
      if (min_x > max_x) continue;

      const float dx = max_x - min_x;
      const float dy = max_y - min_y;
      const float dz = max_z - min_z;
      const float radius = 0.5f * std::max(dx, dy);

      if (radius < 0.06f || radius > 0.20f) continue;
      if (dz < 1.0f || dz > 1.8f) continue;

      mission_msgs::Obstacle o;
      o.center.x = 0.5f * (min_x + max_x);
      o.center.y = 0.5f * (min_y + max_y);
      o.center.z = 0.5f * (min_z + max_z);
      o.radius = radius;
      o.height = dz;
      o.confidence = std::min(1.0f, static_cast<float>(c.indices.size()) / 100.0f);
      out.push_back(o);
    }
    return out;
  }

  bool detectGate(const Cloud::Ptr& cloud, float x, mission_msgs::Gate& gate) {
    const float ymin = -3.0f;
    const float ymax = 0.0f;
    const float bin = 0.05f;
    const int n = static_cast<int>((ymax - ymin) / bin);
    if (n <= 0) return false;

    std::vector<int> cnt(n, 0);
    int total = 0;
    for (const pcl::PointXYZ& p : cloud->points) {
      if (std::fabs(p.x - x) > gate_slab_) continue;
      if (p.z < 0.4f || p.z > 1.8f) continue;
      if (p.y < ymin || p.y >= ymax) continue;
      const int i = static_cast<int>((p.y - ymin) / bin);
      if (i >= 0 && i < n) {
        cnt[i]++;
        total++;
      }
    }
    if (total < 50) return false;

    int best_len = 0;
    int best_start = -1;
    int cur = -1;
    for (int i = 0; i < n; ++i) {
      if (cnt[i] == 0) {
        if (cur < 0) cur = i;
      } else if (cur >= 0) {
        const int len = i - cur;
        if (len > best_len) {
          best_len = len;
          best_start = cur;
        }
        cur = -1;
      }
    }
    if (cur >= 0) {
      const int len = n - cur;
      if (len > best_len) {
        best_len = len;
        best_start = cur;
      }
    }
    if (best_start < 0) return false;

    const float width = static_cast<float>(best_len) * bin;
    if (width < gate_min_w_ || width > gate_max_w_) return false;

    bool has_left = false;
    bool has_right = false;
    for (int i = std::max(0, best_start - 20); i < best_start; ++i) {
      if (cnt[i] > 0) has_left = true;
    }
    for (int i = best_start + best_len;
         i < std::min(n, best_start + best_len + 20); ++i) {
      if (cnt[i] > 0) has_right = true;
    }
    if (!has_left && !has_right) return false;

    gate.pose.pose.position.x = x;
    gate.pose.pose.position.y =
        ymin + (static_cast<float>(best_start) + 0.5f * best_len) * bin;
    gate.pose.pose.position.z = 1.2f;
    gate.pose.pose.orientation.x = 0.0;
    gate.pose.pose.orientation.y = 0.0;
    gate.pose.pose.orientation.z = 0.0;
    gate.pose.pose.orientation.w = 1.0;
    gate.inner_size.x = 0.2f;
    gate.inner_size.y = width;
    gate.inner_size.z = 2.0f;
    gate.valid = true;
    gate.confidence = std::min(1.0f, static_cast<float>(total) / 500.0f);
    return true;
  }

  void publishDebug(const Cloud::Ptr& cloud, const std_msgs::Header& header) {
    sensor_msgs::PointCloud2 msg;
    pcl::toROSMsg(*cloud, msg);
    msg.header = header;
    pub_debug_.publish(msg);
  }

  void publishObstacles(const std::vector<mission_msgs::Obstacle>& obs,
                        const std_msgs::Header& header) {
    mission_msgs::ObstacleArray arr;
    arr.header = header;
    arr.obstacles = obs;
    pub_obs_.publish(arr);
  }

  void publishMarkers(const std::vector<mission_msgs::Obstacle>& obs,
                      const mission_msgs::Gate& gate,
                      const std_msgs::Header& header) {
    visualization_msgs::MarkerArray arr;
    int id = 0;
    for (const mission_msgs::Obstacle& o : obs) {
      visualization_msgs::Marker m;
      m.header = header;
      m.ns = "obstacles";
      m.id = id++;
      m.type = visualization_msgs::Marker::CYLINDER;
      m.action = visualization_msgs::Marker::ADD;
      m.pose.position.x = o.center.x;
      m.pose.position.y = o.center.y;
      m.pose.position.z = 0.5f * o.height;
      m.pose.orientation.w = 1.0;
      m.scale.x = 2.0f * o.radius;
      m.scale.y = 2.0f * o.radius;
      m.scale.z = o.height;
      m.color.r = 1.0f;
      m.color.g = 0.0f;
      m.color.b = 0.0f;
      m.color.a = 0.5f;
      arr.markers.push_back(m);
    }
    if (gate.valid) {
      visualization_msgs::Marker m;
      m.header = header;
      m.ns = "gate";
      m.id = 1000;
      m.type = visualization_msgs::Marker::ARROW;
      m.action = visualization_msgs::Marker::ADD;
      m.pose = gate.pose.pose;
      m.scale.x = 1.0f;
      m.scale.y = 0.1f;
      m.scale.z = 0.1f;
      m.color.r = 0.0f;
      m.color.g = 1.0f;
      m.color.b = 0.0f;
      m.color.a = 0.8f;
      arr.markers.push_back(m);
    }
    pub_marker_.publish(arr);
  }

  ros::NodeHandle nh_;
  ros::Subscriber sub_;
  ros::Publisher pub_obs_;
  ros::Publisher pub_gate_;
  ros::Publisher pub_debug_;
  ros::Publisher pub_marker_;

  std::string cloud_topic_;
  std::string expected_frame_;
  double voxel_leaf_;
  double cluster_tol_;
  int min_cluster_;
  int max_cluster_;
  double gate_x_;
  double gate_slab_;
  double gate_min_w_;
  double gate_max_w_;
  bool use_sor_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "mission_perception");
  MissionPerception node;
  ros::spin();
  return 0;
}
