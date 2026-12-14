#include "terrain_analyzer/terrain_analyzer.hpp"
#include "terrain_analyzer/msg/terrain_analysis.hpp"
#include "terrain_analyzer/msg/slope_regions.hpp"

#include<rclcpp/rclcpp.hpp>
#include<sensor_msgs/msg/point_cloud2.hpp>
#include<sensor_msgs/point_cloud2_iterator.hpp>
#include<nav_msgs/msg/occupancy_grid.hpp>
#include<visualization_msgs/msg/marker_array.hpp>

#include<Eigen/Dense>
#include<Eigen/Eigenvalues>

#include<cmath>
#include<array>
#include<limits>
#include<chrono>
#include<memory>
#include<vector>
#include<algorithm>
#include<cstdint>
#include<stdexcept>
#include<unordered_set>

#include<unordered_map> 
#include<functional>
#include<tf2_ros/buffer.h>
#include<tf2_ros/transform_listener.h>
#include<tf2/exceptions.h>

#include<geometry_msgs/msg/transform_stamped.hpp>
#include "terrain_analyzer/msg/tunnel_status.hpp"

struct GridIndex
{
    int x;
    int y;
    bool operator==(const GridIndex & other)const
    {
        return x == other.x && y == other.y;
    }
};

struct TerrainCell
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    double ground_height = 0.0;
    double ground_a = 0.0;
    double ground_b = 0.0;
    double ground_c = 0.0;
    bool ground_valid = false;

    double lambda1 = 0.0;
    double lambda2 = 0.0;
    double lambda3 = 0.0;

    double linearity = 0.0;
    double planarity = 0.0;
    double scattering = 0.0;
    
    Eigen::Vector3d normal = Eigen::Vector3d::Zero();

    double slope = 0.0;
    double height_std = 0.0;

    double residual_mean = 0.0;
    double residual_std = 0.0;

    double outlier_ratio = 0.0;

    std::size_t point_count = 0;
    bool valid = false;
    int64_t last_update_ns = 0;

    double confidence = 0.0;
    double traversability = 0.0;

    uint8_t terrain_type = 0;
};

uint8_t classifyTerrain(const TerrainCell & cell)
{
    if (!cell.valid)
    {
        return 0;
    }
    if (cell.slope < 10.0 * M_PI / 180.0 && cell.planarity > 0.8)
    {
        return 1;
    }
    if (cell.slope >= 10.0 * M_PI / 180.0 && cell.slope < 30.0 * M_PI / 180.0 && cell.planarity > 0.7)
    {
        return 2;
    }
    if (cell.scattering > 0.1)
    {
        return 3;
    }
     if (cell.linearity > 0.6)
    {
        return 5;
    }
    if (cell.planarity < 0.5)
    {
        return 4;
    }
   
    return 0;
};

struct GridIndexHash
{
    std::size_t operator()(const GridIndex & index)const
    {
        const std::size_t h1 = std::hash<int>{}(index.x);
        const std::size_t h2 = std::hash<int>{}(index.y);
        return h1 ^ (h2 << 1);
    }
};

const char * terrainTypeToString(uint8_t type)
{
    switch (type)
    {
        case 1: 
            return "FLAT";
        case 2: 
            return "SLOPE";
        case 3: 
            return "ROUGH";
        case 4: 
            return "IRREGULAR";
        case 5: 
            return "EDGE";
        default: 
            return "UNKNOWN";
    }
}
class TerrainAnalyzerNode : public rclcpp::Node
{
    public:
      TerrainAnalyzerNode()
      : Node("terrain_analyzer_node"),
        tf_buffer_(this->get_clock()),
        tf_listener_(tf_buffer_)
      {
        pointcloud_topic_ = this->declare_parameter<std::string>("pointcloud_topic","/livox/lidar");
        filtered_pointcloud_topic_ = this->declare_parameter<std::string>("filtered_pointcloud_topic", "/terrain_filtered_points");

        target_frame_ = this->declare_parameter<std::string>("target_frame","odom");
        //base_frame_ = this->declare_parameter<std::string>("base_frame","base_link_fake");
        base_frame_ = this->declare_parameter<std::string>("base_frame","base_link");
        
        min_points_ = this->declare_parameter<int>("min_points", 30);
        cell_size_ = this->declare_parameter<double>("cell_size", 0.5);
        turn_trigger_distance_ = this->declare_parameter<double>("turn_trigger_distance", 0.8);
        tunnel_exit_pass_distance_ = this->declare_parameter<double>("tunnel_exit_pass_distance", 0.3);
        tunnel_confirm_required_ = this->declare_parameter<int>("tunnel_confirm_required", 5);
        tunnel_lost_required_ = this->declare_parameter<int>("tunnel_lost_required", 10);
        tunnel_exit_confirm_required_ = this->declare_parameter<int>("tunnel_exit_confirm_required", 5);
        map_radius_ = this->declare_parameter<double>("map_radius", 5.0);
        cell_timeout_ = this->declare_parameter<double>("cell_timeout", 2.0);
        slope_ground_filter_height_ = this->declare_parameter<double>("slope_ground_filter_height", 0.08);

        if(min_points_ < 3)
        {
            throw std::invalid_argument("min_points must be >= 3");
        }
        if(!std::isfinite(cell_size_) || cell_size_ <= 0.0)
        {
            throw std::invalid_argument("cell_size must be finite and > 0");
        }
        if(!std::isfinite(map_radius_) || map_radius_ <= 0.0) 
        {
            throw std::invalid_argument("map_radius must be finite and > 0");
        }
        if(!std::isfinite(cell_timeout_) || cell_timeout_ <= 0.0)
        {
            throw std::invalid_argument("cell_timeout must be finite and > 0");
        }

        subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            pointcloud_topic_,
            rclcpp::SensorDataQoS(),
            std::bind(&TerrainAnalyzerNode::pointCloudCallback,this,std::placeholders::_1)
        );
        terrain_pub_= this->create_publisher<terrain_analyzer::msg::TerrainAnalysis>("/terrain_analysis",10);
        filtered_pointcloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(filtered_pointcloud_topic_, rclcpp::SensorDataQoS());
        marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/terrain_markers",10);
        costmap_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/terrain_costmap",10);
        slope_regions_pub_ = this->create_publisher<terrain_analyzer::msg::SlopeRegions>("/slope_regions", 10);
        tunnel_status_pub_ = this->create_publisher<terrain_analyzer::msg::TunnelStatus>("/tunnel_status", 10);

        timer_ = this->create_wall_timer(std::chrono::milliseconds(200),std::bind(&TerrainAnalyzerNode::cleanupTimerCallback,this));

        RCLCPP_INFO(this->get_logger(),"Terrain Analyzer started.");
        RCLCPP_INFO(this->get_logger(),"PointCloud topic: %s",pointcloud_topic_.c_str());
      }
    private:
      void cleanupTimerCallback()
      {
        if(!have_robot_pose_)
        {
            return;
        }
        const int64_t now_ns = this->now().nanoseconds();

        for(auto it = terrain_map_.begin(); it != terrain_map_.end();)
        {
            const auto & cell = it->second;
            
            const double dx = cell.x - last_robot_x_;
            const double dy = cell.y - last_robot_y_;

            const double distance = std::sqrt(dx * dx + dy * dy);
            const double age = (now_ns - cell.last_update_ns) / 1e9;

            if(distance > map_radius_ || age > cell_timeout_)
            {
                it = terrain_map_.erase(it);
            } 
            else
            {
                ++it;
            }
        }
        publishTerrainCostmap(last_robot_x_, last_robot_y_);
        builtin_interfaces::msg::Time stamp;
        stamp.sec = static_cast<int32_t>(now_ns / 1000000000LL);
        stamp.nanosec = static_cast<uint32_t>(now_ns % 1000000000LL);

        publishTerrainAnalysisAndMarkers(stamp);
      }

      std::vector<std::vector<GridIndex>> findSlopeRegions()
      {
        std::unordered_set<GridIndex, GridIndexHash> visited;
        std::vector<std::vector<GridIndex>> slope_regions;

        for(const auto & item : terrain_map_)
        {
            const GridIndex & start_index = item.first;
            const TerrainCell & start_cell = item.second;

            if(!start_cell.valid || start_cell.terrain_type != 2)
            {
                continue;
            }

            if(visited.count(start_index) > 0)
            {
                continue;
            }

            std::vector<GridIndex> region;
            std::vector<GridIndex> stack;

            stack.push_back(start_index);
            visited.insert(start_index);

            while(!stack.empty())
            {
                GridIndex current = stack.back();
                stack.pop_back();

                region.push_back(current);

                for(int dx = -1; dx <= 1; ++dx)
                {
                    for(int dy = -1; dy <= 1; ++dy)
                    {
                        if(dx == 0 && dy == 0)
                        {
                            continue;
                        }
                        GridIndex neighbor{current.x + dx, current.y + dy};
                        auto it = terrain_map_.find(neighbor);

                        if(it == terrain_map_.end())
                        {
                            continue;
                        }
                        const TerrainCell & neighbor_cell = it->second;

                        if(!neighbor_cell.valid || neighbor_cell.terrain_type != 2)
                        {
                            continue;
                        }
                        if(visited.count(neighbor) > 0)
                        {
                            continue;
                        }

                        visited.insert(neighbor);
                        stack.push_back(neighbor);
                    }
                }
            }
            slope_regions.push_back(region);
        }
        return slope_regions;
      }
    
      void publishTerrainAnalysisAndMarkers(const builtin_interfaces::msg::Time & stamp)
      {
        terrain_analyzer::msg::TerrainAnalysis terrain_msg;
        terrain_msg.header.stamp = stamp;
        terrain_msg.header.frame_id = target_frame_;

        for (const auto & item : terrain_map_)
        {
            const auto & cell = item.second;

            if (!cell.valid)
            {
                continue;
            }

            terrain_msg.x.push_back(cell.x);
            terrain_msg.y.push_back(cell.y);
            terrain_msg.z.push_back(cell.z);

            terrain_msg.lambda1.push_back(cell.lambda1);
            terrain_msg.lambda2.push_back(cell.lambda2);
            terrain_msg.lambda3.push_back(cell.lambda3);

            terrain_msg.linearity.push_back(cell.linearity);
            terrain_msg.planarity.push_back(cell.planarity);
            terrain_msg.scattering.push_back(cell.scattering);

            terrain_msg.normal_x.push_back(cell.normal.x());
            terrain_msg.normal_y.push_back(cell.normal.y());
            terrain_msg.normal_z.push_back(cell.normal.z());

            terrain_msg.slope.push_back(cell.slope);

            terrain_msg.mean_height.push_back(cell.z);
            terrain_msg.ground_height.push_back(cell.ground_height);
            terrain_msg.ground_valid.push_back(cell.ground_valid);
            terrain_msg.height_std.push_back(cell.height_std);

            terrain_msg.residual_mean.push_back(cell.residual_mean);
            terrain_msg.residual_std.push_back(cell.residual_std);

            terrain_msg.outlier_ratio.push_back(cell.outlier_ratio);

            terrain_msg.terrain_type.push_back(cell.terrain_type);

            terrain_msg.point_count.push_back(static_cast<uint32_t>(cell.point_count));

            terrain_msg.confidence.push_back(cell.confidence);

            terrain_msg.traversability.push_back(cell.traversability);
        }
        terrain_pub_->publish(terrain_msg);

        visualization_msgs::msg::MarkerArray marker_array;
        // 清除上一帧的所有地形 Marker
        visualization_msgs::msg::Marker delete_marker;
        delete_marker.action = visualization_msgs::msg::Marker::DELETEALL;
        marker_array.markers.push_back(delete_marker);

        int marker_id = 0;
        for (const auto & item : terrain_map_)
        {
            const auto & cell = item.second;
            if (!cell.valid)
            {
                continue;
            }
            visualization_msgs::msg::Marker marker;

            marker.header.stamp = stamp;
            marker.header.frame_id = target_frame_;

            marker.ns = "terrain";
            marker.id = marker_id++;

            marker.type = visualization_msgs::msg::Marker::CUBE;
            marker.action = visualization_msgs::msg::Marker::ADD;

            marker.pose.position.x = cell.x;
            marker.pose.position.y = cell.y;
            marker.pose.position.z = cell.z;

            marker.pose.orientation.x = 0.0;
            marker.pose.orientation.y = 0.0;
            marker.pose.orientation.z = 0.0;
            marker.pose.orientation.w = 1.0;

            marker.scale.x = cell_size_;
            marker.scale.y = cell_size_;

            marker.scale.z = 0.05;

            const double t = std::max(0.0, std::min(cell.traversability, 1.0));

            marker.color.r = 1.0 - t;
            marker.color.g = t;
            marker.color.b = 0.0;

            marker.color.a = 0.8;
            marker_array.markers.push_back(marker);                                                                                   
        }

        const auto slope_regions = findSlopeRegions();
        int slope_marker_id = 0;
        for(const auto & region : slope_regions)
        {
            if(region.size() < 3)
            {
                continue;
            }
            visualization_msgs::msg::Marker slope_marker;

            slope_marker.header.stamp = stamp;
            slope_marker.header.frame_id = target_frame_;

            slope_marker.ns = "slope_regions";
            slope_marker.id = slope_marker_id++;

            slope_marker.type = visualization_msgs::msg::Marker::CUBE_LIST;
            slope_marker.action = visualization_msgs::msg::Marker::ADD;

            slope_marker.pose.orientation.w = 1.0;

            slope_marker.scale.x = cell_size_;
            slope_marker.scale.y = cell_size_;
            slope_marker.scale.z = 0.08;

            slope_marker.color.r = 0.0;
            slope_marker.color.g = 0.3;
            slope_marker.color.b = 1.0;
            slope_marker.color.a = 0.9;

            for(const auto & index : region)
            {
                auto it = terrain_map_.find(index);
                if(it == terrain_map_.end() || !it->second.valid)
                {
                    continue;
                }
                geometry_msgs::msg::Point point;

                point.x = it->second.x;
                point.y = it->second.y;
                point.z = it->second.z + 0.08;

                slope_marker.points.push_back(point);
            }

            if(!slope_marker.points.empty())
            {
                marker_array.markers.push_back(slope_marker);
            }
        }
        RCLCPP_INFO(this->get_logger(),"Terrain map cell: %zu",terrain_map_.size());
        marker_pub_->publish(marker_array);
      }

      void publishTerrainCostmap(double robot_x, double robot_y)
      {
        nav_msgs::msg::OccupancyGrid costmap;

        costmap.header.stamp = this->now();
        costmap.header.frame_id = target_frame_;

        costmap.info.resolution = static_cast<float>(cell_size_);

        const int cells = static_cast<int>(std::ceil(2.0 * map_radius_ / cell_size_));

        costmap.info.width = static_cast<uint32_t>(cells);
        costmap.info.height = static_cast<uint32_t>(cells);

        costmap.info.origin.position.x = std::floor((robot_x - map_radius_) / cell_size_) * cell_size_;
        costmap.info.origin.position.y = std::floor((robot_y - map_radius_) / cell_size_) * cell_size_;
        costmap.info.origin.position.z = 0.0;

        const double origin_x = costmap.info.origin.position.x;
        const double origin_y = costmap.info.origin.position.y;

        costmap.info.origin.orientation.w = 1.0;

        costmap.data.assign(static_cast<std::size_t>(cells) * cells, static_cast<int8_t>(-1));

        for (const auto & item : terrain_map_)
        {
            const auto & cell = item.second;

            if (!cell.valid)
                continue;

            const int grid_x = static_cast<int>(std::floor((cell.x - origin_x) / cell_size_));
            const int grid_y = static_cast<int>(std::floor((cell.y - origin_y) / cell_size_));

            if (grid_x < 0 || grid_y < 0 || grid_x >= cells || grid_y >= cells)
            {
                continue;
            }
            
            const std::size_t index = static_cast<std::size_t>(grid_y) * cells + grid_x;
            const double traversability = std::clamp(cell.traversability, 0.0, 1.0);
            int cost = static_cast<int>(std::round((1.0 - traversability) * 100.0));

            if (cell.slope > 30.0 * M_PI / 180.0)
            {
                cost = 100;
            }
            costmap.data[index] = cost;
        }
        
        costmap_pub_->publish(costmap);
      }

      TerrainCell fuseTerrainCell(
        const TerrainCell & old_cell,
        const TerrainCell & new_cell
      )
      {
        const double alpha = 0.5;

        TerrainCell fused = old_cell;

        fused.x = new_cell.x;
        fused.y = new_cell.y;
        fused.z = (1.0 - alpha) * old_cell.z + alpha * new_cell.z;

        if(new_cell.ground_valid)
        {
            if(old_cell.ground_valid)
            {
                //新旧地面平面参数进行融合
                fused.ground_height = (1.0 - alpha) * old_cell.ground_height + alpha * new_cell.ground_height;
                fused.ground_a = (1.0 - alpha) * old_cell.ground_a + alpha * new_cell.ground_a;
                fused.ground_b = (1.0 - alpha) * old_cell.ground_b + alpha * new_cell.ground_b;
                fused.ground_c = (1.0 - alpha) * old_cell.ground_c + alpha * new_cell.ground_c;
            }
            else
            {
                //旧栅格没有有效地面，直接采用当前帧结果
                fused.ground_height = new_cell.ground_height;
                fused.ground_a = new_cell.ground_a;
                fused.ground_b = new_cell.ground_b;
                fused.ground_c = new_cell.ground_c;
            }
            fused.ground_valid = true;
        }
        else
        { 
            //当前帧地面无效，保留旧栅格数据
            fused.ground_height = old_cell.ground_height;
            fused.ground_a = old_cell.ground_a;
            fused.ground_b = old_cell.ground_b;
            fused.ground_c = old_cell.ground_c;
            fused.ground_valid = old_cell.ground_valid;
        }

        fused.lambda1 = (1.0 - alpha) * old_cell.lambda1 + alpha * new_cell.lambda1;
        fused.lambda2 = (1.0 - alpha) * old_cell.lambda2 + alpha * new_cell.lambda2;
        fused.lambda3 = (1.0 - alpha) * old_cell.lambda3 + alpha * new_cell.lambda3;

        fused.linearity = (1.0 - alpha) * old_cell.linearity + alpha * new_cell.linearity;
        fused.planarity = (1.0 - alpha) * old_cell.planarity + alpha * new_cell.planarity;
        fused.scattering = (1.0 - alpha) * old_cell.scattering + alpha * new_cell.scattering; 

        fused.slope = (1.0 - alpha) * old_cell.slope + alpha * new_cell.slope;

        fused.height_std = (1.0 - alpha) * old_cell.height_std + alpha * new_cell.height_std;

        fused.residual_mean = (1.0 - alpha) * old_cell.residual_mean + alpha * new_cell.residual_mean;
        fused.residual_std = (1.0 - alpha) * old_cell.residual_std + alpha * new_cell.residual_std;

        fused.outlier_ratio = (1.0 - alpha) * old_cell.outlier_ratio + alpha * new_cell.outlier_ratio;

        fused.confidence = (1.0 - alpha) * old_cell.confidence + alpha * new_cell.confidence;

        fused.traversability = (1.0 - alpha) * old_cell.traversability + alpha * new_cell.traversability;

        fused.point_count = new_cell.point_count;
        fused.last_update_ns = new_cell.last_update_ns;

        Eigen::Vector3d new_normal = new_cell.normal;
        if(old_cell.normal.dot(new_normal) < 0.0)
        {
            new_normal = -new_normal;
        }
        Eigen::Vector3d normal_sum = (1.0 - alpha) * old_cell.normal + alpha * new_normal;
        if(normal_sum.norm() > 1e-6)
        {
            fused.normal = normal_sum.normalized();
        }
        else
        {
            fused.normal = old_cell.normal;
        }
        if(fused.normal.z() < 0.0)
        {
            fused.normal = -fused.normal;
        }

        fused.valid = true;

        fused.terrain_type = classifyTerrain(fused);
        
        return fused;
      }
      void pointCloudCallback(
        const sensor_msgs::msg::PointCloud2::SharedPtr msg
      )
      {
       std::vector<Eigen::Vector3d> points;
       std::vector<Eigen::Vector3d> filtered_points;

        //查询 livox_frame->odom
        geometry_msgs::msg::TransformStamped transform;
        try
        {
            transform = tf_buffer_.lookupTransform(
                target_frame_,
                msg->header.frame_id,
                rclcpp::Time(msg->header.stamp),
                rclcpp::Duration::from_seconds(0.1)
            );
        }
        catch(const tf2::TransformException & ex)
        {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(),
                *this->get_clock(),
                2000,
                "TF lookup failed: %s",
                ex.what()
            );
            return;
        }
        //查询 base_link_fake->odom
        geometry_msgs::msg::TransformStamped base_transform;
        try
        {
            base_transform = tf_buffer_.lookupTransform(
                target_frame_,
                base_frame_,
                rclcpp::Time(msg->header.stamp),
                rclcpp::Duration::from_seconds(0.1)
            );
        }
        catch(const tf2::TransformException & ex)
        {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(),
                *this->get_clock(),
                2000,
                "Base TF lookup failed: %s",
                ex.what()
            );
            return;
        }

        const double robot_x = base_transform.transform.translation.x;
        const double robot_y = base_transform.transform.translation.y;

        const auto & q = base_transform.transform.rotation;
        const double robot_yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));

        last_robot_x_ = robot_x;
        last_robot_y_ = robot_y;
        have_robot_pose_ = true;

        try{
            sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg,"x");
            sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg,"y");
            sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg,"z");

            Eigen::Quaterniond rotation(
                transform.transform.rotation.w,
                transform.transform.rotation.x,
                transform.transform.rotation.y,
                transform.transform.rotation.z
            );
            Eigen::Vector3d translation(
                transform.transform.translation.x,
                transform.transform.translation.y,
                transform.transform.translation.z 
            );
            for(
                ; iter_x != iter_x.end(); 
                ++iter_x, ++iter_y, ++iter_z
            )
            {
               // 读取雷达坐标系下的点
               Eigen::Vector3d point_lidar(
                   static_cast<double>(*iter_x),
                   static_cast<double>(*iter_y),
                   static_cast<double>(*iter_z)
               );
              
               // 转换到 odom 坐标系
               Eigen::Vector3d point_odom = rotation * point_lidar + translation;
               
               const double x = point_odom.x();
               const double y = point_odom.y();
               const double z = point_odom.z();

                if (
                    !std::isfinite(x) ||
                    !std::isfinite(y) ||
                    !std::isfinite(z)
                )
                {
                    continue;
                }
                points.emplace_back(x,y,z);
            }
                
        }
        catch (const std::exception & e)
        {
            RCLCPP_ERROR(this->get_logger(),"Failed to read PointCloud2: %s",e.what());
            return;
        }

        std::unordered_map<GridIndex,std::vector<Eigen::Vector3d>,GridIndexHash> grids;
        for (const auto & point : points)
        {
            const int grid_x = static_cast<int>(std::floor(point.x() / cell_size_));
            const int grid_y = static_cast<int>(std::floor(point.y() / cell_size_));
            GridIndex index{grid_x, grid_y};
            grids[index].push_back(point);
        }

        std::vector<GridIndex> point_grid_indices;
        point_grid_indices.reserve(points.size());
        for(const auto & point : points)
        {
            const int grid_x = static_cast<int>(std::floor(point.x() / cell_size_));
            const int grid_y = static_cast<int>(std::floor(point.y() / cell_size_));

            point_grid_indices.push_back(GridIndex{grid_x, grid_y});
        }


        std::vector<TerrainCell> terrain_cells;
        int flat_count = 0;
        int slope_count = 0;
        int rough_count = 0;
        int irregular_count = 0;
        int edge_count = 0;
        int unknown_count = 0;

        for (const auto & grid : grids)
        {
            const GridIndex & index = grid.first;
            const auto & grid_points = grid.second;

            const double center_x = (static_cast<double>(index.x) + 0.5) * cell_size_;
            const double center_y = (static_cast<double>(index.y) + 0.5) * cell_size_;

            if (grid_points.size() < static_cast<std::size_t>(min_points_))
            {
                continue;
            }

            const auto grid_result = analyzer_.analyze(grid_points, center_x, center_y);
            if (!grid_result.valid)
            {
                continue;
            }
            const double center_z = grid_result.mean_height;
            
            TerrainCell cell;
            cell.last_update_ns = this->now().nanoseconds();

            cell.x = center_x;
            cell.y = center_y;
            cell.z = center_z;

            cell.ground_height = grid_result.ground_height;
            cell.ground_a = grid_result.ground_a;
            cell.ground_b = grid_result.ground_b;
            cell.ground_c = grid_result.ground_c;
            cell.ground_valid = grid_result.ground_valid;

            cell.lambda1 = grid_result.lambda1;
            cell.lambda2 = grid_result.lambda2;
            cell.lambda3 = grid_result.lambda3;

            cell.linearity = grid_result.linearity;
            cell.planarity = grid_result.planarity;
            cell.scattering = grid_result.scattering;

            cell.normal = grid_result.normal;

            cell.slope = grid_result.slope;

            cell.height_std = grid_result.height_std;

            cell.residual_mean = grid_result.residual_mean;
            cell.residual_std = grid_result.residual_std;

            cell.outlier_ratio = grid_result.outlier_ratio;

            cell.point_count = grid_points.size();

            const double point_confidence = std::min(static_cast<double>(grid_points.size()) / 200.0, 1.0);
            const double planarity_confidence = std::max(0.0, std::min(cell.planarity, 1.0));
            const double outlier_confidence = std::max(0.0, 1.0 - std::min(cell.outlier_ratio, 1.0));

            cell.confidence = 0.5 * point_confidence + 0.3 * planarity_confidence + 0.2 * outlier_confidence;

            const double max_traversable_slope = 30.0 * M_PI / 180.0;

            const double slope_score = std::clamp(1.0 - cell.slope / max_traversable_slope, 0.0, 1.0);
            const double roughness_score = std::clamp(1.0 - cell.residual_std / 0.05, 0.0, 1.0);
            const double scattering_score = std::clamp(1.0 - cell.scattering / 0.2, 0.0, 1.0);
            const double outlier_score = std::clamp(1.0 - cell.outlier_ratio / 0.5, 0.0, 1.0);
            const double confidence_score = std::clamp(cell.confidence, 0.0, 1.0);

            if (cell.slope > max_traversable_slope)
            {
                cell.traversability = 0.0;
            }
            else
            {
                cell.traversability = 0.35 * slope_score + 0.25 * roughness_score + 0.15 * scattering_score + 0.10 * outlier_score + 0.15 * confidence_score;
            }

            switch (cell.terrain_type)
            {
                case 3:
                    cell.traversability = std::min(cell.traversability, 0.45);
                    break;
                case 4:
                    cell.traversability = std::min(cell.traversability, 0.30);
                    break;
                case 5:
                    cell.traversability = std::min(cell.traversability, 0.50);
                    break;
                default:
                    break;
            }
            cell.traversability = std::clamp(cell.traversability, 0.0, 1.0);

            cell.valid = true;

            cell.terrain_type = classifyTerrain(cell);
            switch (cell.terrain_type)
            {
                case 1:
                    flat_count++;
                    break;
                case 2:
                    slope_count++;
                    break;
                case 3:
                    rough_count++;
                    break;
                case 4:
                    irregular_count++;
                    break;
                case 5:
                    edge_count++;
                    break;
                default:
                    unknown_count++;
                    break;
            }

            terrain_cells.push_back(cell);

            RCLCPP_INFO_THROTTLE(this->get_logger(),*this->get_clock(),1000,"grid=(%d,%d) | " "center=(%.2f,%.2f,%.2f) | " "type=%s | " "points=%zu | " "slope=%.2f deg | " "normal=(%.3f,%.3f,%.3f) | " "planarity=%.3f | " "scattering=%.3f | " "lambda=[%.5f, %.5f, %.5f] | " "height_std=%.5f | " "confidence=%.3f | " "traversability=%.3f",index.x,index.y,cell.x,cell.y,cell.z,terrainTypeToString(cell.terrain_type),grid_points.size(),cell.slope * 180.0 / M_PI,cell.normal.x(),cell.normal.y(),cell.normal.z(),cell.planarity,cell.scattering,cell.lambda1,cell.lambda2,cell.lambda3,cell.height_std,cell.confidence,cell.traversability);
        }

        struct GroundPlane
        {
            double a = 0.0;
            double b = 0.0;
            double c = 0.0;
            bool valid = false;

        };
        std::unordered_map<GridIndex, GroundPlane, GridIndexHash> current_ground_map;


        for(const auto & cell : terrain_cells)
        {
            if(!cell.ground_valid)
            {
                continue;
            }

            int grid_x = static_cast<int>(std::floor(cell.x / cell_size_));
            int grid_y = static_cast<int>(std::floor(cell.y / cell_size_));

            GridIndex index{grid_x, grid_y};

            GroundPlane plane;
            plane.a = cell.ground_a;
            plane.b = cell.ground_b;
            plane.c = cell.ground_c;
            plane.valid = true;
           
            current_ground_map[index] = plane;
        }

        std::vector<double> point_ground_heights(points.size(), 0.0);
        std::vector<uint8_t> point_ground_valid(points.size(), 0);

        for(std::size_t i = 0; i < points.size(); ++i)
        {
            const auto it = current_ground_map.find(point_grid_indices[i]);
            if(it == current_ground_map.end() || !it->second.valid)
            {
                continue;
            }
            
            const auto & plane = it->second;

            const double ground_height = plane.a * points[i].x() + plane.b * points[i].y() + plane.c;

            if(!std::isfinite(ground_height))
            {
                continue;
            }
            point_ground_heights[i] = ground_height;
            point_ground_valid[i] = 1;
        }

        std::vector<double> point_relative_heights(points.size(), 0.0);
        std::vector<uint8_t> point_relative_valid(points.size(), 0);

        for(std::size_t i = 0; i < points.size(); ++i)
        {
            if(point_ground_valid[i] == 0) 
            {
                continue;
            }
            const double relative_height = points[i].z() - point_ground_heights[i];
            if(!std::isfinite(relative_height))
            {
                continue;
            }

            point_relative_heights[i] = relative_height;
            point_relative_valid[i] = 1;
        }

        std::vector<Eigen::Vector3d> roof_candidate_points;
        for(std::size_t i = 0; i < points.size(); ++i)
        {
            if(point_relative_valid[i] == 0)
            {
                continue;
            }
            const double height = point_relative_heights[i];

            if(height >= 0.15 && height <= 0.50)
            {
                roof_candidate_points.push_back(points[i]);
            }
        }

        const std::size_t min_roof_component_cells = 20;
        const double roof_cell_size = 0.1;

        std::unordered_map<GridIndex, int, GridIndexHash> roof_grid_counts;
        for(const auto & point : roof_candidate_points)
        {
            const int grid_x = static_cast<int>(std::floor(point.x() / roof_cell_size));
            const int grid_y = static_cast<int>(std::floor(point.y() / roof_cell_size));

            GridIndex index{grid_x, grid_y};

            roof_grid_counts[index]++;
        }

        std::unordered_set<GridIndex, GridIndexHash> roof_visited;
        std::vector<std::vector<GridIndex>> roof_components;

        for(const auto & item : roof_grid_counts)
        {
            const GridIndex & start_index = item.first;
            if(roof_visited.count(start_index) > 0)
            {
                continue;
            }

            std::vector<GridIndex> stack;
            std::vector<GridIndex> component;

            stack.push_back(start_index);
            roof_visited.insert(start_index);

            while(!stack.empty())
            {
                GridIndex current = stack.back();
                stack.pop_back();

                component.push_back(current);

                for(int dx = -1; dx <= 1; ++dx)
                {
                    for(int dy = -1; dy <= 1; ++dy)
                    {
                        if(dx == 0 && dy == 0)
                        {
                            continue;
                        }

                        GridIndex neighbor{current.x + dx, current.y + dy};
                        
                        if(roof_grid_counts.find(neighbor) == roof_grid_counts.end())
                        {
                            continue;
                        }
                        if(roof_visited.count(neighbor) > 0)
                        {
                            continue;
                        }
                        
                        roof_visited.insert(neighbor);
                        stack.push_back(neighbor);
                    }
                }
            }

            roof_components.push_back(component);
        }

        std::vector<std::vector<GridIndex>> large_roof_components;

        for(const auto & component : roof_components)
        {
            if(component.size() < min_roof_component_cells)
            {
                continue;
            }
            large_roof_components.push_back(component);
        }

        struct RoofComponentInfo
        {
            double min_x = 0.0;
            double max_x = 0.0;
            double min_y = 0.0;
            double max_y = 0.0;

            double width = 0.0;
            double height = 0.0;
            double area = 0.0;

            double principal_length = 0.0;
            double principal_width = 0.0;
            double orientation = 0.0;

            double center_x = 0.0;
            double center_y = 0.0;

            double direction_x = 0.0;
            double direction_y = 0.0;

            double entry_x = 0.0;
            double entry_y = 0.0;
            double entry_distance = 0.0;

            double exit_x = 0.0;
            double exit_y = 0.0;

            bool is_in_front = false;

            //左右侧壁与顶部区域的最近距离
            double left_wall_distance = std::numeric_limits<double>::max();
            double right_wall_distance = std::numeric_limits<double>::max();
            //左右侧壁是否存在
            bool left_wall_found = false;
            bool right_wall_found = false;
            //左右侧壁候选格子数量
            int left_wall_count = 0;
            int right_wall_count = 0;

            double min_z = std::numeric_limits<double>::max();
            double max_z = std::numeric_limits<double>::lowest();
            double mean_z = 0.0;
            double z_range = 0.0;

            Eigen::Vector3d normal = Eigen::Vector3d::Zero();
            double plane_rmse = 0.0;

            std::size_t cell_count = 0;
            std::vector<GridIndex> grid_indices;  
        };

        std::vector<RoofComponentInfo> roof_component_infos;
        for(const auto & component : large_roof_components)
        {
            RoofComponentInfo info;

            std::vector<Eigen::Vector3d> component_points;
            component_points.reserve(roof_candidate_points.size());

            int min_grid_x = std::numeric_limits<int>::max();
            int max_grid_x = std::numeric_limits<int>::lowest();
            int min_grid_y = std::numeric_limits<int>::max();
            int max_grid_y = std::numeric_limits<int>::lowest();

            std::unordered_set<GridIndex, GridIndexHash> component_indices;

            for(const auto & index : component)
            {
                component_indices.insert(index);

                min_grid_x = std::min(min_grid_x, index.x);
                max_grid_x = std::max(max_grid_x, index.x);

                min_grid_y = std::min(min_grid_y, index.y);
                max_grid_y = std::max(max_grid_y, index.y);
            }

            double height_sum = 0.0;
            std::size_t height_point_count = 0;

            for(const auto & point : roof_candidate_points)
            {
                const int grid_x = static_cast<int>(std::floor(point.x() / roof_cell_size));
                const int grid_y = static_cast<int>(std::floor(point.y() / roof_cell_size));

                GridIndex index{grid_x, grid_y};
                if(component_indices.find(index) == component_indices.end())
                {
                    continue;
                }
                component_points.push_back(point);

                info.min_z = std::min(info.min_z, point.z());
                info.max_z = std::max(info.max_z, point.z());

                height_sum +=point.z();
                ++height_point_count;
            }

            if(height_point_count == 0)
            {
                continue;
            }

            info.min_x = min_grid_x * roof_cell_size;
            info.max_x = (max_grid_x + 1) * roof_cell_size;

            info.min_y = min_grid_y * roof_cell_size;
            info.max_y = (max_grid_y + 1) * roof_cell_size;

            info.width = info.max_x - info.min_x;
            info.height = info.max_y - info.min_y;

            info.area = component.size() * roof_cell_size * roof_cell_size;

            info.center_x = (info.min_x + info.max_x) * 0.5;
            info.center_y = (info.min_y + info.max_y) * 0.5;

            info.mean_z = height_sum / height_point_count;
            info.z_range = info.max_z - info.min_z;

            Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
            for(const auto & point : component_points)
            {
                centroid += point;
            }
            centroid /= static_cast<double>(component_points.size());

            Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
            for(const auto & point : component_points)
            {
                const Eigen::Vector3d centered_point = point - centroid;
                covariance += centered_point * centered_point.transpose();
            }
            covariance /= static_cast<double>(component_points.size());

            Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
            if(solver.info() != Eigen::Success)
            {
                continue;
            }

            Eigen::Vector3d normal = solver.eigenvectors().col(0);
            if(normal.norm() < 1e-6)
            {
                continue;
            }
            normal.normalize();

            if(normal.z() < 0.0)
            {
                normal = -normal;
            }
            info.normal = normal;

            double squared_error_sum = 0.0;
            for(const auto & point : component_points)
            {
                const double distance = normal.dot(point - centroid);
                squared_error_sum += distance * distance;
            }

            info.plane_rmse = std::sqrt(squared_error_sum / static_cast<double>(component_points.size()));

            //计算顶部区域 XY 栅格中心的协方差
            Eigen::Vector2d grid_centroid = Eigen::Vector2d::Zero();
            for(const auto & index : component)
            {
                grid_centroid.x() += (index.x + 0.5) * roof_cell_size;
                grid_centroid.y() += (index.y + 0.5) * roof_cell_size;
            }
            grid_centroid /= static_cast<double>(component.size());

            Eigen::Matrix2d covariance_xy = Eigen::Matrix2d::Zero();
            for(const auto & index : component)
            {
                Eigen::Vector2d grid_center((index.x + 0.5) * roof_cell_size, (index.y + 0.5) * roof_cell_size);
                Eigen::Vector2d centered = grid_center - grid_centroid;
                covariance_xy +=centered * centered.transpose();
            }
            covariance_xy /= static_cast<double>(component.size());

            Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> xy_solver(covariance_xy);
            if(xy_solver.info() != Eigen::Success)
            {
                continue;
            }

            Eigen::Vector2d principal_direction = xy_solver.eigenvectors().col(1);
            info.orientation = std::atan2(principal_direction.y(), principal_direction.x());

            const double cos_theta = std::cos(info.orientation);
            const double sin_theta = std::sin(info.orientation);

            double min_u = std::numeric_limits<double>::max();
            double max_u = std::numeric_limits<double>::lowest();
            double min_v = std::numeric_limits<double>::max();
            double max_v = std::numeric_limits<double>::lowest();

            for(const auto & index : component)
            {
                const double x = (index.x + 0.5) * roof_cell_size;
                const double y = (index.y + 0.5) * roof_cell_size;

                const double dx = x - grid_centroid.x();
                const double dy = y - grid_centroid.y();
                
                const double u = dx * cos_theta + dy * sin_theta;
                const double v = -dx * sin_theta + dy * cos_theta;

                min_u = std::min(min_u, u);
                max_u = std::max(max_u, u);

                min_v = std::min(min_v, v);
                max_v = std::max(max_v, v);
            }

            const double half_extent = roof_cell_size * 0.5 * (std::abs(cos_theta) + std::abs(sin_theta));

            info.principal_length = max_u - min_u + 2.0 * half_extent;
            info.principal_width = max_v - min_v + 2.0 * half_extent;

            //PCA得到的隧道纵向方向，方向正负存在二义性
            Eigen::Vector2d tunnel_direction(std::cos(info.orientation), std::sin(info.orientation));
            //机器人当前前进方向
            Eigen::Vector2d robot_forward(std::cos(robot_yaw), std::sin(robot_yaw));

            //统一隧道方向，使其尽可能指向机器人前方
            double direction_alignment = tunnel_direction.dot(robot_forward);
            if(direction_alignment < 0.0)
            {
                tunnel_direction = -tunnel_direction;
                direction_alignment = -direction_alignment;
            }

            info.direction_x = tunnel_direction.x();
            info.direction_y = tunnel_direction.y();

            //判断隧道是否位于机器人前方，且方向与机器人前进方向基本一致
            const Eigen::Vector2d tunnel_center = grid_centroid;
            const Eigen::Vector2d robot_position(robot_x, robot_y);

            double min_longitudinal = std::numeric_limits<double>::max();
            double max_longitudinal = std::numeric_limits<double>::lowest();

            for (const auto & index : component)
            {
                const Eigen::Vector2d grid_center((index.x + 0.5) * roof_cell_size, (index.y + 0.5) * roof_cell_size);
                const double longitudinal = (grid_center - grid_centroid).dot(tunnel_direction);

                min_longitudinal = std::min(min_longitudinal, longitudinal);
                max_longitudinal = std::max(max_longitudinal, longitudinal);
            }
            const double boundary_half_extent =  roof_cell_size * 0.5 * (std::abs(tunnel_direction.x()) + std::abs(tunnel_direction.y()));

            const Eigen::Vector2d entry_position = tunnel_center + tunnel_direction * (min_longitudinal - boundary_half_extent);
            const Eigen::Vector2d exit_position = tunnel_center + tunnel_direction * (max_longitudinal + boundary_half_extent);

            const Eigen::Vector2d robot_to_entry = entry_position - robot_position;
            info.is_in_front = robot_to_entry.dot(robot_forward) > 0.0 && direction_alignment >= std::cos(30.0 * M_PI / 180.0);

            info.entry_x = entry_position.x();
            info.entry_y = entry_position.y();

            info.exit_x = exit_position.x();
            info.exit_y = exit_position.y();

            info.entry_distance = robot_to_entry.dot(robot_forward);

            info.cell_count = component.size();
            info.grid_indices = component;

            //顶部区域宽度方向的单位向量
            const Eigen::Vector2d width_direction(-sin_theta, cos_theta);
            for(const auto & cell : terrain_cells)
            {
                if(!cell.valid || !cell.ground_valid || cell.planarity < 0.5)
                {
                    continue;
                }
                if(!std::isfinite(cell.ground_a) || !std::isfinite(cell.ground_b) || !std::isfinite(cell.ground_c) || !std::isfinite(cell.x) || !std::isfinite(cell.y) || !std::isfinite(cell.z))
                {
                    continue;
                }
                const double wall_ground_height = cell.ground_a * cell.x + cell.ground_b * cell.y + cell.ground_c;
                if(!std::isfinite(wall_ground_height))
                {
                    continue;
                }
                const double wall_relative_height = cell.z - wall_ground_height;

                if(wall_relative_height < 0.03 || wall_relative_height > 0.45)
                {
                    continue;
                }
                //侧壁法向量应接近水平
                if(!cell.normal.allFinite() || std::abs(cell.normal.z()) > 0.5)
                {
                    continue;
                }
                //侧壁法向量应接近顶部区域的宽度方向
                const Eigen::Vector2d wall_normal(cell.normal.x(), cell.normal.y());

                if(wall_normal.norm() < 1e-6)
                {
                    continue;
                }
                
                const double normal_alignment = std::abs(wall_normal.normalized().dot(width_direction));
                if(normal_alignment < 0.7)
                {
                    continue;
                }

                const double dx = cell.x - grid_centroid.x();
                const double dy = cell.y - grid_centroid.y();

                //沿顶部区域长度方向的投影
                const double longitudinal = dx * cos_theta + dy * sin_theta;
                //沿顶部区域宽度方向的投影
                const double lateral = dx * width_direction.x() + dy * width_direction.y();

                if(std::abs(longitudinal) > info.principal_length * 0.5 + cell_size_)
                {
                    continue;
                }

                //计算左右两侧侧壁与顶部区域边缘的距离
                const double wall_distance = std::abs(lateral) - info.principal_width * 0.5;
                if(wall_distance < 0.0 || wall_distance > 0.75)
                {
                    continue;
                }
                //顶部区域到侧壁的距离不能过大
                if(info.principal_width + 2.0 * wall_distance > 1.6)
                {
                    continue;

                }
                if(lateral < 0.0)
                {
                    info.left_wall_found = true;
                    info.left_wall_count++;

                    info.left_wall_distance = std::min(info.left_wall_distance, wall_distance);
                }
                else
                {
                    info.right_wall_found = true;
                    info.right_wall_count++;

                    info.right_wall_distance = std::min(info.right_wall_distance, wall_distance);
                }
            }

            //隧道顶部挡板的几何尺寸初筛
            if(info.principal_length < 0.5 || info.principal_length > 1.2 || info.principal_width < 0.5 || info.principal_width > 1.0 || info.area < 0.20 || info.area > 1.10)
               {
                continue;
               }

               //检查顶部区域是否具有足够的长宽比例
               const double aspect_ratio = info.principal_length / std::max(info.principal_width, 1e-6);
               if(aspect_ratio < 1.2)
               {
                continue;
               }

               if(info.plane_rmse > 0.025)
               {
                continue;
               }
               if(info.normal.z() < 0.5)
               {
                continue;
               }

               //顶部区域两侧必须同时存在侧壁候选
               if(!info.left_wall_found || !info.right_wall_found)
               {
                continue;
               }
               // 左右两侧至少各有 2 个侧壁候选栅格
               if(info.left_wall_count < 2 || info.right_wall_count < 2)
               {
                continue;
               }
               //两侧侧壁距离必须符合隧道结构的合理范围
               if(info.left_wall_distance > 0.75 || info.right_wall_distance > 0.75)
               {
                continue;
               }
               //左右侧壁距离不应相差过大
               if(std::abs(info.left_wall_distance - info.right_wall_distance) > 0.35)
               {
                continue;
               }
            roof_component_infos.push_back(info);
        }

        //发布当前帧的隧道识别结果
        terrain_analyzer::msg::TunnelStatus tunnel_msg;

        tunnel_msg.header.stamp = msg->header.stamp;
        tunnel_msg.header.frame_id = target_frame_;

        tunnel_msg.tunnel_detected = false;
        tunnel_msg.tunnel_in_front = false;

        tunnel_msg.entry_x = 0.0;
        tunnel_msg.entry_y = 0.0;
        tunnel_msg.entry_distance = 0.0;

        tunnel_msg.tunnel_length = 0.0;
        tunnel_msg.tunnel_width = 0.0;

        //从已通过几何筛选的隧道候选中，选择距离机器人最近的一个
        const RoofComponentInfo * nearest_tunnel = nullptr;
        for (const auto & info : roof_component_infos)
        {
            if (info.is_in_front && (!nearest_tunnel || info.entry_distance < nearest_tunnel->entry_distance))
            {
                nearest_tunnel = &info;
            }
        }

        if (tunnel_exit_confirmed_ && nearest_tunnel != nullptr && nearest_tunnel->is_in_front && nearest_tunnel->entry_distance > turn_trigger_distance_)
        {
            tunnel_exit_valid_ = false;
            tunnel_exit_confirmed_ = false;
            tunnel_exit_confirm_count_ = 0;

            tunnel_confirmed_ = false;
            tunnel_confirm_count_ = 0;
            tunnel_lost_count_ = 0;

            confirmed_roof_cells_.clear();

            last_tunnel_entry_valid_ = false;

            RCLCPP_INFO(this->get_logger(), "New tunnel detected, reset tunnel state.");
        }

        if (nearest_tunnel != nullptr && nearest_tunnel->is_in_front)
        {
            tunnel_lost_count_ = 0;

            if (last_tunnel_entry_valid_)
            {
                const double dx = nearest_tunnel->entry_x - last_tunnel_entry_x_;
                const double dy = nearest_tunnel->entry_y - last_tunnel_entry_y_;
 
                const double position_diff = std::hypot(dx, dy);

                if (position_diff <= tunnel_position_tolerance_)
                {
                    ++tunnel_confirm_count_;
                }
                else
                {
                    tunnel_confirm_count_ = 1;
                    tunnel_confirmed_ = false;

                    tunnel_exit_valid_ = false;
                    tunnel_exit_confirmed_ = false;
                    tunnel_exit_confirm_count_ = 0;

                    confirmed_roof_cells_.clear();
                    RCLCPP_WARN(this->get_logger(), "Tunnel entry position changed, reset tunnel tracking.");
                }
            }
            else
            {
                tunnel_confirm_count_ = 1;
            }

            last_tunnel_entry_x_ = nearest_tunnel->entry_x;
            last_tunnel_entry_y_ = nearest_tunnel->entry_y;
            last_tunnel_entry_valid_ = true;

            if (tunnel_confirm_count_ >= tunnel_confirm_required_)
            {
                tunnel_confirmed_ = true;
            }
        }
        else
        {
            ++tunnel_lost_count_;

            if (tunnel_lost_count_ >= tunnel_lost_required_)
            {
                tunnel_confirm_count_ = 0;          
                last_tunnel_entry_valid_ = false;

                if(!tunnel_exit_valid_)
                {
                    tunnel_confirmed_ = false;
                }

                confirmed_roof_cells_.clear();
            }
        }


        //保存已经确认的隧道出口位置
        if (tunnel_confirmed_ && nearest_tunnel != nullptr && nearest_tunnel->is_in_front && !tunnel_exit_valid_)
        {
            tunnel_exit_x_ = nearest_tunnel->exit_x;
            tunnel_exit_y_ = nearest_tunnel->exit_y;

            tunnel_exit_direction_x_ = nearest_tunnel->direction_x;
            tunnel_exit_direction_y_ = nearest_tunnel->direction_y;

            tunnel_exit_valid_ = true;
            RCLCPP_INFO(this->get_logger(), "record out position: x=%.3f, y=%.3f", tunnel_exit_x_, tunnel_exit_y_);
        }

        if (tunnel_exit_valid_ && !tunnel_exit_confirmed_)
       {
            Eigen::Vector2d robot_position(robot_x, robot_y);
            Eigen::Vector2d exit_position(tunnel_exit_x_, tunnel_exit_y_);

            Eigen::Vector2d exit_direction(tunnel_exit_direction_x_, tunnel_exit_direction_y_);
            Eigen::Vector2d robot_to_exit = robot_position - exit_position;

            double passed_distance = robot_to_exit.dot(exit_direction);

            if (passed_distance > tunnel_exit_pass_distance_)
            {
                tunnel_exit_confirm_count_++;
            }
            else
            {
                tunnel_exit_confirm_count_ = 0;
            }
            if (tunnel_exit_confirm_count_ >= tunnel_exit_confirm_required_)
            {
                tunnel_exit_confirmed_ = true;
                RCLCPP_INFO(this->get_logger(), "out tunnel and recover");
            }

       }

        //填充当前帧最近隧道的信息
        if (nearest_tunnel != nullptr)
        {
            tunnel_msg.entry_x = nearest_tunnel->entry_x;
            tunnel_msg.entry_y = nearest_tunnel->entry_y;
            tunnel_msg.entry_distance = nearest_tunnel->entry_distance;

            tunnel_msg.tunnel_length = nearest_tunnel->principal_length;
            tunnel_msg.tunnel_width = nearest_tunnel->principal_width;
        }
        //保持已经确认的前方隧道状态
        tunnel_msg.tunnel_in_front = tunnel_confirmed_ && !tunnel_exit_confirmed_;

        //只有连续确认后才发布隧道已确认
        tunnel_msg.tunnel_detected = tunnel_confirmed_;
        tunnel_msg.tunnel_exited = tunnel_exit_confirmed_;
        tunnel_msg.can_turn = tunnel_confirmed_ && !tunnel_exit_confirmed_ && nearest_tunnel != nullptr && nearest_tunnel->is_in_front && nearest_tunnel->entry_distance > 0.0 && nearest_tunnel->entry_distance <= turn_trigger_distance_;

        tunnel_msg.header.stamp = this->now();
        tunnel_msg.header.frame_id = "odom";
        tunnel_status_pub_->publish(tunnel_msg);

        if (tunnel_confirmed_ && !tunnel_exit_confirmed_ && nearest_tunnel != nullptr && nearest_tunnel->is_in_front)
        {
            confirmed_roof_cells_.clear();

            for(const auto & index : nearest_tunnel->grid_indices)
            {
                confirmed_roof_cells_.insert(index);
            }
        }
        if (tunnel_exit_confirmed_)
        {
            confirmed_roof_cells_.clear();
        }

        std::unordered_set<GridIndex, GridIndexHash> slope_cells;
        for(const auto & cell : terrain_cells)
        {
            if(!cell.valid || !cell.ground_valid)
            {
                continue;
            }
            if(cell.terrain_type != 2)
            {
                continue;
            }
            const int grid_x = static_cast<int>(std::floor(cell.x / cell_size_));
            const int grid_y = static_cast<int>(std::floor(cell.y / cell_size_));

            slope_cells.insert(GridIndex{grid_x, grid_y});
        }

        filtered_points.reserve(points.size());
        for(std::size_t i = 0; i < points.size(); ++i)
        {
            bool is_roof_point = false;
            bool is_slope_ground_point = false;

            if(point_relative_valid[i] != 0)
            {
                const double height = point_relative_heights[i];
                if(height >= 0.15 && height <= 0.50)
                {
                    const int roof_grid_x = static_cast<int>(std::floor(points[i].x() / roof_cell_size));
                    const int roof_grid_y = static_cast<int>(std::floor(points[i].y() / roof_cell_size));
                    const GridIndex roof_index{roof_grid_x, roof_grid_y};
                    
                    if(confirmed_roof_cells_.find(roof_index) != confirmed_roof_cells_.end())
                    {
                        is_roof_point = true;
                    }
                }
            }
            if(!is_roof_point && point_ground_valid[i] != 0)
            {
                if(slope_cells.find(point_grid_indices[i]) != slope_cells.end())
                {
                    const double height = point_relative_heights[i];
                    if(std::abs(height) <= slope_ground_filter_height_)
                    {
                        is_slope_ground_point = true;
                    }
                }
            }
            if(!is_roof_point && !is_slope_ground_point)
            {
                filtered_points.push_back(points[i]);
            }
        }

        sensor_msgs::msg::PointCloud2 filtered_msg;

        filtered_msg.header.stamp = msg->header.stamp;
        filtered_msg.header.frame_id = target_frame_;

        sensor_msgs::PointCloud2Modifier modifier(filtered_msg);
        modifier.setPointCloud2FieldsByString(1, "xyz");
        modifier.resize(filtered_points.size());

        sensor_msgs::PointCloud2Iterator<float> iter_x(filtered_msg, "x");
        sensor_msgs::PointCloud2Iterator<float> iter_y(filtered_msg, "y");
        sensor_msgs::PointCloud2Iterator<float> iter_z(filtered_msg, "z");

        for(const auto & point : filtered_points)
        {
            *iter_x = static_cast<float>(point.x());
            *iter_y = static_cast<float>(point.y());
            *iter_z = static_cast<float>(point.z());

            ++iter_x;
            ++iter_y;
            ++iter_z;
        }
        filtered_pointcloud_pub_->publish(filtered_msg);

        for (const auto & cell : terrain_cells)
        {
            const int grid_x = static_cast<int>(std::floor(cell.x / cell_size_));
            const int grid_y = static_cast<int>(std::floor(cell.y / cell_size_));

            GridIndex index{grid_x, grid_y};

            auto it = terrain_map_.find(index);

            if (it == terrain_map_.end())
            {
                terrain_map_[index] = cell;
            }
            else
            {
                it->second = fuseTerrainCell(it->second, cell);
            }
        }

        const int64_t now_ns = this->now().nanoseconds();
        for (auto it = terrain_map_.begin(); it != terrain_map_.end(); )
        {
            const auto & cell = it->second;

            const double dx = cell.x - robot_x;
            const double dy = cell.y - robot_y;

            const double distance = std::sqrt(dx * dx + dy * dy);
            const double age = static_cast<double>(now_ns - cell.last_update_ns) / 1e9;
            
            if (distance > map_radius_ || age > cell_timeout_)  
            {
                it = terrain_map_.erase(it);
            }
            else
            {
                ++it;
            }
        }

        const auto slope_regions = findSlopeRegions();

        terrain_analyzer::msg::SlopeRegions slope_regions_msg;

        slope_regions_msg.header.stamp = msg->header.stamp;
        slope_regions_msg.header.frame_id = target_frame_;

        for(std::size_t i = 0; i < slope_regions.size(); ++i)
        {
            const auto & region = slope_regions[i];

            double slope_sum = 0.0;
            double max_slope = 0.0;

            double center_x = 0.0;
            double center_y = 0.0;

            double uphill_x_sum = 0.0;
            double uphill_y_sum = 0.0;

            std::size_t uphill_direction_count = 0;

            double sum_xx = 0.0;
            double sum_yy = 0.0;
            double sum_xy = 0.0;

            std::size_t valid_count = 0;

            double min_x = 0.0;
            double max_x = 0.0;
            double min_y = 0.0;
            double max_y = 0.0;

            for(const auto & index : region)
            {
                auto it = terrain_map_.find(index);
                if(it == terrain_map_.end() || !it->second.valid)
                {
                    continue;
                }

                const auto & cell = it->second;
                slope_sum += cell.slope;
                max_slope = std::max(max_slope, cell.slope);

                Eigen::Vector3d normal = cell.normal;
                if(normal.allFinite())
                {
                    const double normal_norm = normal.norm();
                    
                     if(normal_norm >= 1e-6)
                     {
                        normal.normalize();

                         if(normal.z() < 0.0)
                         {
                            normal = -normal;
                         }
                         const double horizontal_norm = std::hypot(normal.x(), normal.y());

                         if(horizontal_norm > 1e-6)
                         {
                            uphill_x_sum += -normal.x() / horizontal_norm;
                            uphill_y_sum += -normal.y() / horizontal_norm;

                            ++uphill_direction_count;
                         }
                     }
                }
            
                center_x += cell.x;
                center_y += cell.y;

                sum_xx += cell.x * cell.x;
                sum_yy += cell.y * cell.y;
                sum_xy += cell.x * cell.y;

                if(valid_count == 0)
                {
                    min_x = cell.x;
                    max_x = cell.x;
                    min_y = cell.y;
                    max_y = cell.y;
                }
                else
                {
                    min_x = std::min(min_x, cell.x);
                    max_x = std::max(max_x, cell.x);
                    min_y = std::min(min_y, cell.y);
                    max_y = std::max(max_y, cell.y);
                }
                ++valid_count;
            }

            if(valid_count == 0)
            {
                continue;
            }
            if(valid_count < 3)
            {
                continue;
            }
            const double average_slope = slope_sum / valid_count;

            center_x /= valid_count;
            center_y /= valid_count;

            const double uphill_norm = std::hypot(uphill_x_sum, uphill_y_sum);
            
            double uphill_direction = 0.0;
            bool uphill_direction_valid = false;

            const double direction_consistency = 
                uphill_direction_count > 0
                    ? uphill_norm / static_cast<double>(uphill_direction_count)
                    : 0.0;
            if(uphill_direction_count > 0 && direction_consistency > 0.1)
            {
                uphill_direction = std::atan2(uphill_y_sum, uphill_x_sum);
                uphill_direction_valid = true;
            }


            const double covariance_xx = sum_xx / valid_count - center_x * center_x;
            const double covariance_yy = sum_yy / valid_count - center_y * center_y;
            const double covariance_xy = sum_xy / valid_count - center_x * center_y;

            const double orientation = 0.5 * std::atan2(2.0 * covariance_xy, covariance_xx - covariance_yy);

            const double cos_theta = std::cos(orientation);
            const double sin_theta = std::sin(orientation);

            double min_u = std::numeric_limits<double>::max();
            double max_u = std::numeric_limits<double>::lowest();
            double min_v = std::numeric_limits<double>::max();
            double max_v = std::numeric_limits<double>::lowest();

            for(const auto & index : region)
            {
                auto it = terrain_map_.find(index);
                if(it == terrain_map_.end() || !it->second.valid)
                continue;

                const auto & cell = it->second;

                const double dx = cell.x - center_x;
                const double dy = cell.y - center_y;

                const double u = dx * cos_theta + dy * sin_theta;
                const double v = -dx * sin_theta + dy * cos_theta;

                min_u = std::min(min_u, u);
                max_u = std::max(max_u, u);
                min_v = std::min(min_v, v);
                max_v = std::max(max_v, v);
            }

            const double half_extent = cell_size_ * 0.5 * (std::abs(cos_theta) + std::abs(sin_theta));
            const double principal_length = max_u - min_u + 2.0 * half_extent;
            const double principal_width = max_v - min_v + 2.0 * half_extent;
            
            const double area = static_cast<double>(valid_count) * cell_size_ * cell_size_;

            const uint32_t region_id = static_cast<uint32_t>(slope_regions_msg.region_id.size());

            slope_regions_msg.region_id.push_back(region_id);

            slope_regions_msg.center_x.push_back(center_x);
            slope_regions_msg.center_y.push_back(center_y);

            const double half_cell = cell_size_ * 0.5;

            slope_regions_msg.min_x.push_back(min_x - half_cell);
            slope_regions_msg.max_x.push_back(max_x + half_cell);
            slope_regions_msg.min_y.push_back(min_y - half_cell);
            slope_regions_msg.max_y.push_back(max_y + half_cell);
            
            const double region_width = (max_x - min_x) + cell_size_;
            const double region_height = (max_y - min_y) + cell_size_;

            slope_regions_msg.width.push_back(region_width);
            slope_regions_msg.height.push_back(region_height);

            slope_regions_msg.orientation.push_back(orientation);
            slope_regions_msg.principal_length.push_back(principal_length);
            slope_regions_msg.principal_width.push_back(principal_width);

            slope_regions_msg.area.push_back(area);

            slope_regions_msg.average_slope.push_back(average_slope);
            slope_regions_msg.maximum_slope.push_back(max_slope);

            // 保存区域平均上坡方向及其有效性
            slope_regions_msg.uphill_direction.push_back(uphill_direction);
            slope_regions_msg.uphill_direction_valid.push_back(uphill_direction_valid);

            slope_regions_msg.cell_count.push_back(static_cast<uint32_t>(valid_count));

            RCLCPP_INFO(this->get_logger(), "Slope Region %zu | Cells=%zu | Area=%.2f m2 |" "Center=(%.2f, %.2f) | Average Slope=%.2f deg |" "Maximum Slope=%.2f deg", i, valid_count, area, center_x, center_y, average_slope * 180.0 / M_PI, max_slope * 180.0 / M_PI);
        }

        const std::size_t region_count = slope_regions_msg.region_id.size();

        if(
            slope_regions_msg.center_x.size() != region_count ||
            slope_regions_msg.center_y.size() != region_count ||
            slope_regions_msg.min_x.size() != region_count ||
            slope_regions_msg.max_x.size() != region_count ||
            slope_regions_msg.min_y.size() != region_count ||
            slope_regions_msg.max_y.size() != region_count ||
            slope_regions_msg.width.size() != region_count ||
            slope_regions_msg.height.size() != region_count ||
            slope_regions_msg.orientation.size() != region_count ||
            slope_regions_msg.principal_length.size() != region_count ||
            slope_regions_msg.principal_width.size() != region_count ||
            slope_regions_msg.area.size() != region_count ||
            slope_regions_msg.average_slope.size() != region_count ||
            slope_regions_msg.maximum_slope.size() != region_count ||
            slope_regions_msg.uphill_direction.size() != region_count ||
            slope_regions_msg.uphill_direction_valid.size() != region_count ||
            slope_regions_msg.cell_count.size() != region_count
        )
        {
            RCLCPP_ERROR(this->get_logger(), "SlopeRegions message has inconsistent array sizes!");
            return;
        }

        slope_regions_pub_->publish(slope_regions_msg);
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "Published slope regions: %zu", slope_regions_msg.region_id.size());

        publishTerrainCostmap(robot_x, robot_y);
        publishTerrainAnalysisAndMarkers(msg->header.stamp);

        RCLCPP_INFO(this->get_logger(),"Terrain summary: " "FLAT=%d | " "SLOPE=%d | " "ROUGH=%d | " "IRREGULAR=%d | " "EDGE=%d | " "UNKNOWN=%d", flat_count,slope_count,rough_count,irregular_count,edge_count,unknown_count);
      }  

      tf2_ros::Buffer tf_buffer_;
      tf2_ros::TransformListener tf_listener_;

      std::string pointcloud_topic_;
      std::string filtered_pointcloud_topic_;

      std::string target_frame_;
      std::string base_frame_;

      int min_points_;
      double cell_size_;
      double map_radius_;
      double cell_timeout_;
      double slope_ground_filter_height_;

      double last_robot_x_ = 0.0;
      double last_robot_y_ = 0.0;
      bool have_robot_pose_ = false;

      terrain_analyzer::TerrainAnalyzer analyzer_;

      std::unordered_map<GridIndex, TerrainCell, GridIndexHash> terrain_map_;
      std::unordered_set<GridIndex, GridIndexHash> confirmed_roof_cells_;

      rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
      rclcpp::Publisher<terrain_analyzer::msg::TerrainAnalysis>::SharedPtr terrain_pub_;
      rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr filtered_pointcloud_pub_;
      rclcpp::Publisher<terrain_analyzer::msg::SlopeRegions>::SharedPtr slope_regions_pub_;

      rclcpp::Publisher<terrain_analyzer::msg::TunnelStatus>::SharedPtr tunnel_status_pub_;
       
      //隧道折头触发距离（m）
      double turn_trigger_distance_ = 0.8;
      //确认机器人越过隧道出口的距离（m）
      double tunnel_exit_pass_distance_ = 0.3;

      //隧道出口位置（odom坐标系）
      double tunnel_exit_x_ = 0.0;
      double tunnel_exit_y_ = 0.0;

      double tunnel_exit_direction_x_ = 0.0;
      double tunnel_exit_direction_y_ = 0.0;

      bool tunnel_exit_valid_ = false;

      //隧道穿越连续确认
      int tunnel_exit_confirm_count_ = 0;     
      int tunnel_exit_confirm_required_ = 5;

      bool tunnel_exit_confirmed_ = false;  //是否已经确认穿过隧道

      int tunnel_confirm_count_ = 0;    //隧道连续帧确认
      int tunnel_confirm_required_ = 5;  //连续确认所需帧数

      int tunnel_lost_count_ = 0;
      int tunnel_lost_required_ = 10;

      bool tunnel_confirmed_ = false;   //隧道是否已经确认

      // 上一帧检测到的隧道入口位置
      double last_tunnel_entry_x_ = 0.0;
      double last_tunnel_entry_y_ = 0.0;

      bool last_tunnel_entry_valid_ = false;    //是否存在上一帧有效的隧道入口位置
      const double tunnel_position_tolerance_ = 0.3;  //连续帧入口位置允许的最大偏差（m）


      rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
      rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_pub_;
      rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc,char ** argv)
{
    rclcpp::init(argc,argv);
    rclcpp::spin(std::make_shared<TerrainAnalyzerNode>());
    rclcpp::shutdown();

    return 0;
}