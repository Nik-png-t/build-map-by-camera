#include <builder_map.hpp>

int main(int argc, char **argv){
    ros::init(argc, argv, "build_map_node");
	ros::NodeHandle n;
    ros::Rate rate(60);

    BuilderMap builder(n);
    while (ros::ok()){
        builder.send_voxels_map();
        ros::spinOnce();
        rate.sleep();
    }
    
    return 0;
}