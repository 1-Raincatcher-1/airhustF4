#include <ros/ros.h>//节点生命周期，通信机制，时间与日至，参数与工具
#include <mavros_msgs/PositionTarget.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/State.h>
#include <nav_msgs/Odometry.h>//用于表示机器人在自由空间中位置和速度估计值的标准类型Odometry

const double TARGET_Z  = 1.2;    // 目标高度
const double HOLD_TIME = 3.0;    // 悬停时间
const double ERR_Z     = 0.15;   // 到达误差

mavros_msgs::State  current_state;
double z_now = 0.0;

void state_cb(const mavros_msgs::State::ConstPtr& msg){current_state = *msg;}
void odom_cb(const nav_msgs::Odometry::ConstPtr& msg)/*ConstPtr&是一个智能指针，高效传指针，const保证只读，nav_msgs就是上面提到的数据格式*/
{
    z_now = msg->pose.pose.position.z;/*当接收到一帧Odometry数据时，提取出无人机当前的高度，并保存到z_now里；msgs->通过指针访问数据包；pose层层访问到位姿>geometry_msgs/pose>position>z*/
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "flight_node");    //启动“flight_node"这个节点
    ros::NodeHandle nh;    //创建节点句柄nh

    ros::Subscriber state_sub = nh.subscribe("/mavros/state", 10, state_cb);
    ros::Subscriber odom_sub = nh.subscribe("/mavros/local_position/odom", 10, odom_cb);       /*通过nh订阅名为/mavros/local_position/odom的话题，一旦这个题目有新话题来，就调用上面写的函数odom_cb*/
    ros::Publisher  sp_pub=nh.advertise<mavros_msgs::PositionTarget>("/mavrossetpoint_raw/local", 10);
    ros::ServiceClient set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("/mavros/set_mode");
    ros::ServiceClient arm_client = nh.serviceClient<mavros_msgs::CommandBool>("/mavros/cmd/arming");
    ros::Rate rate(20);   //下面的大循环以_0Hz的；频率运行
    int phase = 0;
    ros::Time last_req = ros::Time::now();
    ros::Time t_reach;

   
    while (ros::ok())
    {
        mavros_msgs::PositionTarget sp;
        sp.type_mask = 1 + 2 + 32 + 64 + 128 + 256 + 2048;   //掩码
        sp.coordinate_frame = 1;
        sp.velocity.x = 0.0;
        sp.velocity.y = 0.0;
        sp.position.z = TARGET_Z;
        sp.yaw = 0.0;

        if (phase == 0)
        {
            if (current_state.mode != "OFFBOARD" &&
                (ros::Time::now() - last_req > ros::Duration(3.0)))
            {
                mavros_msgs::SetMode srv;    //切模式/解锁
                srv.request.custom_mode = "OFFBOARD";    //请求参数
                if (set_mode_client.call(srv) && srv.response.mode_sent)
                    ROS_INFO("OFFBOARD 已请求");
                last_req = ros::Time::now();
            }
            else if (current_state.mode == "OFFBOARD" && !current_state.armed &&
                     (ros::Time::now() - last_req > ros::Duration(3.0))) /*不到3秒不重复发，防止20Hz的那个*/
            {
                mavros_msgs::CommandBool srv;
                srv.request.value = true;
                if (arm_client.call(srv) && srv.response.success)
                    ROS_INFO("解锁成功");
                last_req = ros::Time::now();
            }
            else if (current_state.armed)
            {
                ROS_INFO("已解锁，开始起飞");
                phase = 1;
            }
        }
        else if (phase == 1)
        {
            if (std::fabs(z_now - TARGET_Z) < ERR_Z)
            {
                ROS_INFO("到达 %.2f m，开始计时", TARGET_Z);
                t_reach = ros::Time::now();
                phase = 2;
            }
        }
        else if (phase == 2)
        {
            double held = (ros::Time::now() - t_reach).toSec();
            if (held >= HOLD_TIME)
            {
                ROS_INFO("起飞完成：稳定悬停 %.1f 秒", held);
                phase = 3;
            }
        }

        sp_pub.publish(sp);      // 每一轮都发，这是心跳，不管在哪个阶段，哪怕还在等连接，但每隔50ms就得发一次，断0.5秒切AUTO
        ros::spinOnce();
        rate.sleep();
    }
    return 0;
}
