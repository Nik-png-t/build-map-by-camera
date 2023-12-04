#include "builder_map.hpp"

BuilderMap::BuilderMap(ros::NodeHandle node): n(node){
    //user parameter
    qualification = 2;// на сколько кубов будет делится итоговый воксель для расчета наиболее точной позиции больших вокселей при их повороте
    voxel_size = 1; // делиться на 1 без остатка
    map_size = 120;
    need_point_in_cube = 25;
    need_time_in_cube = 18;
    buffering = true;

    is_point = false;
    width = 640;
    height = 480;
    fov = 1.3962634;
    range_max = 8;// не четное число

    local_map_size = qualification*2*range_max*(1/voxel_size);
    rosNodeInit();

    voxel_map = create_map<bool>(map_size);
    local_median_map = create_map<short unsigned int>(local_map_size);
    global_median_map = create_map<short unsigned int>(map_size);
}

BuilderMap::~BuilderMap() {
    delete_map<bool>(map_size, voxel_map);
    delete_map<short unsigned int>(local_map_size, local_median_map);
    delete_map<short unsigned int>(map_size, global_median_map);
}

void BuilderMap::rosNodeInit(){
    cout << "Startin build map" << endl;
    marker_pub = n.advertise<visualization_msgs::Marker>("/visualization_marker", 100);
    local_pos_sub = n.subscribe<geometry_msgs::PoseStamped>("/mavros/local_position/pose", 100, &BuilderMap::local_posCallback, this);
    range_sub = n.subscribe<sensor_msgs::PointCloud2>("/realsense_d435_depth/points", 100, &BuilderMap::cameraRangeCallback, this);

    marker_msgs.action = visualization_msgs::Marker::ADD;
    marker_msgs.header.frame_id = "map";
    marker_msgs.pose.orientation.w = 0;
    marker_msgs.pose.orientation.x = 0;
    marker_msgs.pose.orientation.y = 0;
    marker_msgs.pose.orientation.z = 0;
    marker_msgs.color.a = 1.0f;
    marker_msgs.color.g = 1.0;
    
    
        marker_msgs.type = visualization_msgs::Marker::POINTS;
        marker_msgs.id = 0;

        marker_msgs.scale.x = 0.05;
        marker_msgs.scale.y = 0.05;
        marker_msgs.scale.z = 0.05;

        marker_msgs.type = visualization_msgs::Marker::CUBE_LIST;
        marker_msgs.id = 1;
        
        marker_msgs.scale.x = voxel_size;
        marker_msgs.scale.y = voxel_size;
        marker_msgs.scale.z = voxel_size;
        

}

void BuilderMap::local_posCallback(const geometry_msgs::PoseStamped::ConstPtr& msg){
    local_pos = *msg;
    q = msg->pose.orientation;
}

void BuilderMap::cameraRangeCallback(const sensor_msgs::PointCloud2 msg){
    pcl::PointCloud<pcl::PointXYZ> msg_;
    pcl::fromROSMsg(msg,msg_);

    send_voxels_map(msg_);
}



void BuilderMap::send_array_of_points(pcl::PointCloud<pcl::PointXYZ> msg){
    marker_msgs.points.clear();
    long int j = 0;
    // roll (x-axis rotation)
    double sinr_cosp = 2 * (q.w * q.x + q.y * q.z);
    double cosr_cosp = 1 - 2 * (q.x * q.x + q.y * q.y);
    double yaw = std::atan2(sinr_cosp, cosr_cosp); //roll

    // pitch (y-axis rotation)
    double sinp = std::sqrt(1 + 2 * (q.w * q.y - q.x * q.z));
    double cosp = std::sqrt(1 - 2 * (q.w * q.y - q.x * q.z));
    double roll = 2 * std::atan2(sinp, cosp) - M_PI / 2; // pitch

    // yaw (z-axis rotation)
    double siny_cosp = 2 * (q.w * q.z + q.x * q.y);
    double cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z);
    double pitch = std::atan2(siny_cosp, cosy_cosp); // yaw
    // yaw pitch roll
    MatrixXd rotate_m(3,3);
    rotate_m <<     cos(pitch)*cos(roll),       cos(pitch)*sin(roll)*sin(yaw)-sin(pitch)*cos(yaw),      cos(pitch)*sin(roll)*cos(yaw) +sin(pitch)*sin(yaw),
                    sin(pitch)*cos(roll),       sin(pitch)*sin(roll)*sin(yaw)+cos(pitch)*cos(yaw),      sin(pitch)*sin(roll)*cos(yaw)-cos(pitch)*sin(yaw),
                    -sin(roll),                 cos(roll)*sin(yaw),                                     cos(roll)*cos(yaw);
    Vector3d v, vec;
    for (long int i = 0; j < width*height; i++){
        geometry_msgs::Point temp;
        j = i * 128;
        v[0] = msg[j].z;
        v[1] = -msg[j].x;
        v[2] = -msg[j].y;
        vec = rotate_m * v;
        temp.x = vec[0] + local_pos.pose.position.x;
        temp.y = vec[1] + local_pos.pose.position.y;
        temp.z = vec[2] + local_pos.pose.position.z;
        marker_msgs.points.push_back(temp);
    }
    marker_pub.publish(marker_msgs); 
}

bool BuilderMap::check_in(double x, double y, double z, double max){
    if (max >  x && max> y  && max > z&&\
            -max <= x && -max <= y && -max <= z)
            {return true;}
    else {return false;}
}

void BuilderMap::send_voxels_map(pcl::PointCloud<pcl::PointXYZ> &msg){
    marker_msgs.points.clear();
    // вычисляем углы
    // roll (x-axis rotation)
    double sinr_cosp = 2 * (q.w * q.x + q.y * q.z);
    double cosr_cosp = 1 - 2 * (q.x * q.x + q.y * q.y);
    double yaw = std::atan2(sinr_cosp, cosr_cosp);

    // pitch (y-axis rotation)
    double sinp = std::sqrt(1 + 2 * (q.w * q.y - q.x * q.z));
    double cosp = std::sqrt(1 - 2 * (q.w * q.y - q.x * q.z));
    double roll = 2 * std::atan2(sinp, cosp) - M_PI / 2;

    // yaw (z-axis rotation)
    double siny_cosp = 2 * (q.w * q.z + q.x * q.y);
    double cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z);
    double pitch = std::atan2(siny_cosp, cosy_cosp);

    //строим матрицу поворота для нашего облака точек
    
    MatrixXd rotate_m(3, 3);
    rotate_m <<     cos(pitch)*cos(roll),       cos(pitch)*sin(roll)*sin(yaw)-sin(pitch)*cos(yaw),      cos(pitch)*sin(roll)*cos(yaw) +sin(pitch)*sin(yaw),
                    sin(pitch)*cos(roll),       sin(pitch)*sin(roll)*sin(yaw)+cos(pitch)*cos(yaw),      sin(pitch)*sin(roll)*cos(yaw)-cos(pitch)*sin(yaw),
                    -sin(roll),                 cos(roll)*sin(yaw),                                     cos(roll)*cos(yaw);

    // сохраняем данные для этой итерации можно отключить
    if (buffering){
        buff_x = local_pos.pose.position.x;
        buff_y = local_pos.pose.position.y;
        buff_z = local_pos.pose.position.z;

    }
    // обнуляем карту точек
    cout << 1 << endl;
    for (int i = 0; i < local_map_size; i++)
    {
        for (int j = 0; j < local_map_size; j++) {
            for (int k = 0; k < local_map_size; k++) {
                local_median_map[i][j][k] = 0;
            }
        }
    }

    cout << 2 << endl;
    // записываем каждую точку в её куб
    int j = 0;
    for (long int i = 0; j < width*height; i++){

        j = i; // ширина пропуска (чтобы прогружать в несколько раз меньше точек)
        // находим положение точки на карте
        // смотрим что точка влезает в карту локальную
        if (check_in(msg[j].z, -msg[j].x, -msg[j].y, range_max)){
            // прибавляем к кубу точку
            //cout << range_max <<  (-msg[j].y) << " " << (-msg[j].x) << " " << (msg[j].z) << endl;
            local_median_map[(int)((-msg[j].y+range_max)*(1/voxel_size)*qualification)][(int)((-msg[j].x+range_max)*(1/voxel_size)*qualification)][(int)((msg[j].z+range_max)*(1/voxel_size)*qualification)] += 1;
        }
    }
    cout << 3 << endl;
    // перебираем полученную карту
    // вычисляя его глобальную позицию
    int z, y, x;
    for (int i = 0; i < local_map_size; i++) {
        for (int j = 0; j < local_map_size; j++) {
            for (int k = 0; k < local_map_size; k++){
                x = (rotate_m(0,0)*(k - local_map_size/2) + rotate_m(0,1)*(j - local_map_size/2) + rotate_m(0,2)*(i - local_map_size/2))   / qualification + buff_x*(1/voxel_size);
                y = (rotate_m(1,0)*(k - local_map_size/2) + rotate_m(1,1)*(j - local_map_size/2) + rotate_m(1,2)*(i - local_map_size/2))   / qualification + buff_y*(1/voxel_size);
                z = (rotate_m(2,0)*(k - local_map_size/2) + rotate_m(2,1)*(j - local_map_size/2) + rotate_m(2,2)*(i - local_map_size/2))   / qualification + buff_z*(1/voxel_size);
                // если в кубе больше X точек то
                if (local_median_map[i][j][k] <= need_point_in_cube){continue;}
                // смотрим что куб влезает в карту глобальную
                if (!check_in(x, y, z, map_size/2)){continue;}
                
                x += map_size/2;y += map_size/2;z += map_size/2;
                // записываем данные в глобальную медианую карту 
                if (global_median_map[z][y][x] == need_time_in_cube){continue;}
                global_median_map[z][y][x] +=1;
                // если этот куб появляется не первый раз то добавляем его в воксельную карту
                if (global_median_map[z][y][x] == need_time_in_cube){
                    voxel_map[z][y][x] = 1;
                }
                        
            }
        }
    }
    
    cout << 4 << endl;
    /// сообщение у нас наша воксельная карта
    // вставляем в сообщение воксельную карту
    for (int i = 0; i < map_size; i++) {
        for (int d = 0; d < map_size; d++) { // map_size
            for (int k = 0; k < map_size; k++) {
                if (voxel_map[i][d][k]){
                    geometry_msgs::Point temp; 
                    temp.y = (d - map_size/2)*voxel_size;//- local_map_size/2;// - local_map_size;//(j - map_size/2)*voxel_size;
                    temp.x = (k - map_size/2)*voxel_size;// - local_map_size;//(k - map_size/2)*voxel_size;
                    temp.z = ((i - map_size/2)*voxel_size)- 0.5;// - local_map_size;//(i - map_size/2)*voxel_size;
                    marker_msgs.points.push_back(temp);
                }
            }
        }
    }
    cout << 5 << endl;
    // отправляем сообщение
     marker_pub.publish(marker_msgs);
     // сохраняем карту
     
}

void BuilderMap::save_map(string filename){
    // ../maps/
    string path = "" + filename + ".txt";
    ofstream file("test.txt");
    
    if (!file.is_open()) // если файл не открыт
        cout << "Файл не может быть открыт!\n"; // сообщить об этом
    file << map_size;
    for (int i = 0; i < map_size; i++) {
        for (int j = 0; j < map_size; j++) {
            for (int k = 0; k < map_size; k++) {
                file << " " << voxel_map[i][j][k];
            }
        }
    }
    cout << path;
    file.close();
}

void BuilderMap::upload_map(string filename){
    string path = "../maps/" + filename + ".txt";
    fstream file;
    file.open(path);
    file >> map_size;
    for (int i = 0; i < map_size; i++) {
        for (int j = 0; j < map_size; j++) {
            for (int k = 0; k < map_size; k++) {
                file >> voxel_map[i][j][k];
            }
        }
    }
    file.close();
}

template <class T>
T ***BuilderMap::create_map(const size_t size){
    T*** map = new T**[size];
    for (int i = 0; i < size; i++)
    {
        map[i] = new T*[size];
        for (int j = 0; j < size; j++) {
            map[i][j] = new T[size];
            for (int k = 0; k < size; k++) {
                map[i][j][k] = 0;
            }
        }
    }
    return map;
}

template<class T>
void BuilderMap::delete_map(const size_t size, T***map){
    for (int i = 0; i < size; i++)
    {
        for (int j = 0; j < size; j++) {
            delete[] map[i][j];
        }
        delete[] map[i];
    }
 
    delete[] map;
}



