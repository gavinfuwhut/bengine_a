#include "ros/ros.h"
#include <stdio.h>
#include <stdlib.h>
#include "bengine_legged_msgs/LowCmd.h"
#include "bengine_legged_msgs/LowState.h"
#include "bengine_legged_msgs/MotorCmd.h"
#include "bengine_legged_msgs/MotorState.h"
#include <geometry_msgs/WrenchStamped.h>
#include <sensor_msgs/Imu.h>
#include <std_msgs/Bool.h>
#include <vector>
#include <string.h>
#include <math.h>
#include <nav_msgs/Odometry.h>
#include "body.h"

using namespace std;
using namespace bengine_model;

bool start_up = true;

class multiThread
{
public:
    multiThread(){
        imu_sub = nm.subscribe("/imu", 1, &multiThread::imuCallback, this);
        servo_sub[0] = nm.subscribe("/bengine/RF_hip_controller/state", 1, &multiThread::RFrollCallback, this);
        servo_sub[1] = nm.subscribe("/bengine/RF_thigh_controller/state", 1, &multiThread::RFpitchCallback, this);
        servo_sub[2] = nm.subscribe("/bengine/RF_calf_controller/state", 1, &multiThread::FRcalfCallback, this);
        servo_sub[3] = nm.subscribe("/bengine/LF_hip_controller/state", 1, &multiThread::FLhipCallback, this);
        servo_sub[4] = nm.subscribe("/bengine/LF_thigh_controller/state", 1, &multiThread::FLthighCallback, this);
        servo_sub[5] = nm.subscribe("/bengine/LF_calf_controller/state", 1, &multiThread::FLcalfCallback, this);
        servo_sub[6] = nm.subscribe("/bengine/RB_hip_controller/state", 1, &multiThread::RRhipCallback, this);
        servo_sub[7] = nm.subscribe("/bengine/RB_thigh_controller/state", 1, &multiThread::RRthighCallback, this);
        servo_sub[8] = nm.subscribe("/bengine/RB_calf_controller/state", 1, &multiThread::RRcalfCallback, this);
        servo_sub[9] = nm.subscribe("/bengine/LB_hip_controller/state", 1, &multiThread::RLhipCallback, this);
        servo_sub[10] = nm.subscribe("/bengine/LB_thigh_controller/state", 1, &multiThread::RLthighCallback, this);
        servo_sub[11] = nm.subscribe("/bengine/LB_calf_controller/state", 1, &multiThread::RLcalfCallback, this);
    }

    void imuCallback(const sensor_msgs::Imu & msg)
    { 
        lowState.imu.quaternion[0] = msg.orientation.w;
        lowState.imu.quaternion[1] = msg.orientation.x;
        lowState.imu.quaternion[2] = msg.orientation.y;
        lowState.imu.quaternion[3] = msg.orientation.z;
        ROS_INFO("imu data%f",lowState.imu.quaternion[0]);
    }

    void RFrollCallback(const bengine_legged_msgs::MotorState& msg)
    {
        start_up = false;
        lowState.motorState[0].position = msg.position;
        lowState.motorState[0].velocity = msg.velocity;
        lowState.motorState[0].torque = msg.torque;
    }

    void RFpitchCallback(const bengine_legged_msgs::MotorState& msg)
    {
        lowState.motorState[1].position = msg.position;
        lowState.motorState[1].velocity = msg.velocity;
        lowState.motorState[1].torque = msg.torque;
    }

    void FRcalfCallback(const bengine_legged_msgs::MotorState& msg)
    {
        lowState.motorState[2].position = msg.position;
        lowState.motorState[2].velocity = msg.velocity;
        lowState.motorState[2].torque = msg.torque;
    }

    void FLhipCallback(const bengine_legged_msgs::MotorState& msg)
    {
        start_up = false;
        lowState.motorState[3].position = msg.position;
        lowState.motorState[3].velocity = msg.velocity;
        lowState.motorState[3].torque = msg.torque;
    }

    void FLthighCallback(const bengine_legged_msgs::MotorState& msg)
    {
        lowState.motorState[4].position = msg.position;
        lowState.motorState[4].velocity = msg.velocity;
        lowState.motorState[4].torque = msg.torque;
    }

    void FLcalfCallback(const bengine_legged_msgs::MotorState& msg)
    {
        lowState.motorState[5].position = msg.position;
        lowState.motorState[5].velocity = msg.velocity;
        lowState.motorState[5].torque = msg.torque;
    }

    void RRhipCallback(const bengine_legged_msgs::MotorState& msg)
    {
        start_up = false;
        lowState.motorState[6].position = msg.position;
        lowState.motorState[6].velocity = msg.velocity;
        lowState.motorState[6].torque = msg.torque;
    }

    void RRthighCallback(const bengine_legged_msgs::MotorState& msg)
    {
        lowState.motorState[7].position = msg.position;
        lowState.motorState[7].velocity = msg.velocity;
        lowState.motorState[7].torque = msg.torque;
    }

    void RRcalfCallback(const bengine_legged_msgs::MotorState& msg)
    {
        lowState.motorState[8].position = msg.position;
        lowState.motorState[8].velocity = msg.velocity;
        lowState.motorState[8].torque = msg.torque;
    }

    void RLhipCallback(const bengine_legged_msgs::MotorState& msg)
    {
        start_up = false;
        lowState.motorState[9].position = msg.position;
        lowState.motorState[9].velocity = msg.velocity;
        lowState.motorState[9].torque = msg.torque;
    }

    void RLthighCallback(const bengine_legged_msgs::MotorState& msg)
    {
        lowState.motorState[10].position = msg.position;
        lowState.motorState[10].velocity = msg.velocity;
        lowState.motorState[10].torque = msg.torque;
    }

    void RLcalfCallback(const bengine_legged_msgs::MotorState& msg)
    {
        lowState.motorState[11].position = msg.position;
        lowState.motorState[11].velocity = msg.velocity;
        lowState.motorState[11].torque = msg.torque;
    }


private:
    ros::NodeHandle nm;
    ros::Subscriber servo_sub[12], footForce_sub[4], imu_sub;
};

int main(int argc, char **argv)
{
    ros::init(argc, argv, "laikago_gazebo_servo");

    multiThread listen_publish_obj;
    ros::AsyncSpinner spinner(1); // one threads
    spinner.start();
    usleep(300000); // must wait 300ms, to get first state

    ros::NodeHandle n;
    ros::Publisher lowState_pub; //for rviz visualization
                // ros::Rate loop_rate(1000);
                // the following nodes have been initialized by "gazebo.launch"
    lowState_pub = n.advertise<bengine_legged_msgs::LowState>("/laikago_gazebo/lowState/state", 1);
    servo_pub[0] = n.advertise<bengine_legged_msgs::MotorCmd>("/bengine/RF_hip_controller/command", 1);
    servo_pub[1] = n.advertise<bengine_legged_msgs::MotorCmd>("/bengine/RF_thigh_controller/command", 1);
    servo_pub[2] = n.advertise<bengine_legged_msgs::MotorCmd>("/bengine/RF_calf_controller/command", 1);
    servo_pub[3] = n.advertise<bengine_legged_msgs::MotorCmd>("/bengine/LF_hip_controller/command", 1);
    servo_pub[4] = n.advertise<bengine_legged_msgs::MotorCmd>("/bengine/LF_thigh_controller/command", 1);
    servo_pub[5] = n.advertise<bengine_legged_msgs::MotorCmd>("/bengine/LF_calf_controller/command", 1);
    servo_pub[6] = n.advertise<bengine_legged_msgs::MotorCmd>("/bengine/RB_hip_controller/command", 1);
    servo_pub[7] = n.advertise<bengine_legged_msgs::MotorCmd>("/bengine/RB_thigh_controller/command", 1);
    servo_pub[8] = n.advertise<bengine_legged_msgs::MotorCmd>("/bengine/RB_calf_controller/command", 1);
    servo_pub[9] = n.advertise<bengine_legged_msgs::MotorCmd>("/bengine/LB_hip_controller/command", 1);
    servo_pub[10] = n.advertise<bengine_legged_msgs::MotorCmd>("/bengine/LB_thigh_controller/command", 1);
    servo_pub[11] = n.advertise<bengine_legged_msgs::MotorCmd>("/bengine/LB_calf_controller/command", 1);

    motion_init();

    while (ros::ok()){
        /*
        control logic
        */
        lowState_pub.publish(lowState);
        // sendServoCmd();
    }
    return 0;
}
