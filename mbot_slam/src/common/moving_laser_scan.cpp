#include "common/moving_laser_scan.hpp"
#include "common/utils.hpp"
#include <cmath>

// Linear interpolation for geometry_msgs::msg::Point
inline geometry_msgs::msg::Point linearInterpolatePoint(const geometry_msgs::msg::Point& a,
                                           const geometry_msgs::msg::Point& b,
                                           float t)
{
    geometry_msgs::msg::Point out;
    out.x = a.x + t * (b.x - a.x);
    out.y = a.y + t * (b.y - a.y);
    out.z = a.z + t * (b.z - a.z);
    return out;
}


MovingLaserScan::MovingLaserScan(const sensor_msgs::msg::LaserScan& scan,
                                 const Pose& start_pose,
                                 const Pose& end_pose)
{
    deskewScan(scan, start_pose, end_pose);
}

void MovingLaserScan::deskewScan(const sensor_msgs::msg::LaserScan& scan,
                                     const Pose& start_pose,
                                     const Pose& end_pose)
{
    const size_t num_rays = scan.ranges.size();
    rays_.clear();
    rays_.reserve(num_rays);

    // Extract yaw from quaternions (world-frame base yaw at scan start/end)
    const double yaw_start = yawFromQuaternion(start_pose.orientation);
    const double yaw_end = yawFromQuaternion(end_pose.orientation);
    
    // TODO: Calculate how much the robot body has rotated in total - delta_yaw
    double delta_yaw = yaw_end - yaw_start;
    if (delta_yaw > M_PI) {
        delta_yaw -= 2 * M_PI;
    } else if (delta_yaw <= -M_PI) {
        delta_yaw += 2 * M_PI;
    }


    // Iterate over all beams
    for (size_t i = 0; i < num_rays; ++i)
    {
        const float range = scan.ranges[i];

        // Drop garbage / under-range / out-of-range
        if (std::isnan(range) || range < scan.range_min || range > scan.range_max) {
            continue;
        }

        // TODO: Calculate how much this ray has rotated - delta_lidar
        // Hint: To calculate delta_lidar, check LiDAR Scan’s ROS message type “sensor_msgs/LaserScan” 
        const double delta_lidar = scan.angle_min + i * scan.angle_increment; // for each scan i, we take the starting angle of the first scan and then multiple the angle between idnviidaul scans and multiply by number of scans to get the current rotation of the lidar scanner relative to the mbot

        // TODO: ray.theta = delta_lidar + a fraction of delta_yaw
        double fraction = 0.0;
        if (num_rays > 1) {
            fraction = (double)i / (num_rays - 1);
        }

        InterpolatedRay ray;
        // ray.origin = ?  // Hint: use linearInterpolatePoint()
        // ray.theta  = ? 
        // ray.range  = ?  // Does range change?
        ray.origin = linearInterpolatePoint(start_pose.position, end_pose.position, fraction);
        ray.theta = yaw_start + fraction * delta_yaw + delta_lidar;
        ray.range = range;

        rays_.push_back(ray);
    }
}