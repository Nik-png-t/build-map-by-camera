#include <iostream>
#include <ros/ros.h>
#include <opencv2/opencv.hpp>
//#include "sensor_msgs/Image.h"
//#include "image_transport/image_transport.h"
//#include <cv_bridge/cv_bridge.h>
//#include <sensor_msgs/image_encodings.h>
#include <geometry_msgs/PoseStamped.h>
#include "sensor_msgs/Range.h"
#include "sensor_msgs/Imu.h"
#include "sensor_msgs/LaserScan.h"
#include <visualization_msgs/Marker.h>
#include <fstream>
#include <sensor_msgs/PointCloud2.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <Eigen/Dense>
#include <pcl/point_types.h>
//#include <opencv2/imgproc/imgproc.hpp>
//#include <opencv2/highgui/highgui.hpp>
//#include <random>
//#include <opencv2/imgproc.hpp>

using namespace Eigen;
using namespace std;
using namespace cv;

/*collects information from sensors 
and converts it into a map of the area */
class BuilderMap{
        double                                              voxel_size, fov, range_max,
                                                            need_point_in_cube, need_time_in_cube;
        int                                                 width, height;
        int                                                 map_size, local_map_size, qualification;
        ros::NodeHandle                                     n;
        ros::Subscriber                                     range_sub;
        ros::Subscriber                                     local_pos_sub;
        ros::Publisher                                      map_pub;
        ros::Publisher                                      marker_pub;
        geometry_msgs::PoseStamped                          local_pos;
        visualization_msgs::Marker                          marker_msgs;
        sensor_msgs::PointCloud2                            cloud_msg;
        double                                              local_orientation_w, x_point, y_point, 
                                                            buff_y, buff_x, buff_z;
        std::vector<geometry_msgs::Point>                   points;
        vector<double>                                      x_angle, y_angle, z_angle;
        geometry_msgs::Quaternion                           q;
        bool                                                is_point, buffering;
        bool***                                             voxel_map;
        unsigned short int***                               local_median_map;
        unsigned short int***                               global_median_map;
        
        Vector3d                                            v, v_result;
    public:
        ~BuilderMap();
        BuilderMap(ros::NodeHandle n);
        void rosNodeInit();
        void cameraRangeCallback(const sensor_msgs::PointCloud2 msg);
        void local_posCallback(const geometry_msgs::PoseStamped::ConstPtr& msg);
        void send_voxels_map(pcl::PointCloud<pcl::PointXYZ> &msg);
        void send_array_of_points(pcl::PointCloud<pcl::PointXYZ> msg);
        void range_to_map(double pitch, double roll, double yaw, double x, double y, double z, double& x_r, double& y_r, double& z_r);
        bool check_in(double x, double y, double z, double max);
        template <class T>
        T*** create_map(size_t size);
        template <class T>
        void delete_map(const size_t size, T***map);
        void save_map(string filename);
        void upload_map(string filename);
};

