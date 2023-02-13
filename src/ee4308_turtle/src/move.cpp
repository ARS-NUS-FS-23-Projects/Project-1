#include <ros/ros.h>
#include <stdio.h>
#include <cmath>
#include <errno.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/Twist.h>
#include <std_msgs/Empty.h>
#include "common.hpp"
#include <fstream>

bool target_changed = false;
Position target;
void cbTarget(const geometry_msgs::PointStamped::ConstPtr &msg)
{
    target.x = msg->point.x;
    target.y = msg->point.y;
}

Position pos_rbt(0, 0);
double ang_rbt = 10; // set to 10, because ang_rbt is between -pi and pi, and integer for correct comparison while waiting for motion to load
void cbPose(const geometry_msgs::PoseStamped::ConstPtr &msg)
{
    auto &p = msg->pose.position;
    pos_rbt.x = p.x;
    pos_rbt.y = p.y;

    // euler yaw (ang_rbt) from quaternion <-- stolen from wikipedia
    auto &q = msg->pose.orientation; // reference is always faster than copying. but changing it means changing the referenced object.
    double siny_cosp = 2 * (q.w * q.z + q.x * q.y);
    double cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z);
    ang_rbt = atan2(siny_cosp, cosy_cosp);
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "turtle_move");
    ros::NodeHandle nh;

    // for recording data
    std::ofstream data_file;
    // data_file.open("/home/pbreuer/ROS1/ee4308/a820b/src/ee4308_turtle/data/lin_tuning.txt", std::ios_base::app);
    data_file.open("/home/pbreuer/ROS1/ee4308/a820b/src/ee4308_turtle/data/ang_tuning.txt", std::ios_base::app);

    // Get ROS Parameters
    bool enable_move;
    if (!nh.param("enable_move", enable_move, true))
        ROS_WARN(" TMOVE : Param enable_move not found, set to true");
    bool verbose;
    if (!nh.param("verbose_move", verbose, false))
        ROS_WARN(" TMOVE : Param verbose_move not found, set to false");
    double Kp_lin;
    if (!nh.param("Kp_lin", Kp_lin, 1.0))
        ROS_WARN(" TMOVE : Param Kp_lin not found, set to 1.0");
    double Ki_lin;
    if (!nh.param("Ki_lin", Ki_lin, 0.0))
        ROS_WARN(" TMOVE : Param Ki_lin not found, set to 0");
    double Kd_lin;
    if (!nh.param("Kd_lin", Kd_lin, 0.0))
        ROS_WARN(" TMOVE : Param Kd_lin not found, set to 0");
    double max_lin_vel;
    if (!nh.param("max_lin_vel", max_lin_vel, 0.22))
        ROS_WARN(" TMOVE : Param max_lin_vel not found, set to 0.22");
    double max_lin_acc;
    if (!nh.param("max_lin_acc", max_lin_acc, 1.0))
        ROS_WARN(" TMOVE : Param max_lin_acc not found, set to 1");
    double Kp_ang;
    if (!nh.param("Kp_ang", Kp_ang, 1.0))
        ROS_WARN(" TMOVE : Param Kp_ang not found, set to 1.0");
    double Ki_ang;
    if (!nh.param("Ki_ang", Ki_ang, 0.0))
        ROS_WARN(" TMOVE : Param Ki_ang not found, set to 0");
    double Kd_ang;
    if (!nh.param("Kd_ang", Kd_ang, 0.0))
        ROS_WARN(" TMOVE : Param Kd_ang not found, set to 0");
    double max_ang_vel;
    if (!nh.param("max_ang_vel", max_ang_vel, 2.84))
        ROS_WARN(" TMOVE : Param max_ang_vel not found, set to 2.84");
    double max_ang_acc;
    if (!nh.param("max_ang_acc", max_ang_acc, 4.0))
        ROS_WARN(" TMOVE : Param max_ang_acc not found, set to 4");
    double move_iter_rate;
    if (!nh.param("move_iter_rate", move_iter_rate, 25.0))
        ROS_WARN(" TMOVE : Param move_iter_rate not found, set to 25");

    // Subscribers
    ros::Subscriber sub_target = nh.subscribe("target", 1, &cbTarget);
    ros::Subscriber sub_pose = nh.subscribe("pose", 1, &cbPose);

    // Publishers
    ros::Publisher pub_cmd = nh.advertise<geometry_msgs::Twist>("cmd_vel", 1, true);

    // prepare published messages
    geometry_msgs::Twist msg_cmd; // all properties are initialised to zero.

    // Setup rate
    ros::Rate rate(move_iter_rate); // same as publishing rate of pose topic

    // wait for other nodes to load
    ROS_INFO(" TMOVE : Waiting for topics");
    while (ros::ok() && nh.param("run", true) && ang_rbt == 10) // not dependent on main.cpp, but on motion.cpp;
    {
        rate.sleep();
        ros::spinOnce(); // update the topics
    }

    // Setup variables
    double cmd_lin_vel = 0, cmd_ang_vel = 0;
    double dt;
    double prev_time = ros::Time::now().toSec();

    ////////////////// DECLARE VARIABLES HERE //////////////////

    double pos_err = dist_euc(pos_rbt.x, pos_rbt.y, target.x, target.y);
    double ang_err = limit_angle(atan2(target.y - pos_rbt.y, target.x - pos_rbt.x) - ang_rbt);

    double pos_err_last = pos_err;
    double ang_err_last = ang_err;

    double cmd_lin_vel_last = 0;
    double lin_acc = 0;
    double cmd_ang_vel_last = 0;
    double ang_acc = 0;

    double cmd_lin_vel_factor = 1.0;

    double hyst_offset = M_PI / 12;
    bool reverse = false;

    double pos_iterm = 0;
    double ang_iterm = 0;

    double rise_time_start = 0;
    double rise_time_end = 0;
    bool rise_timer_start = false;
    bool rise_timer_end = false;

    double max_pos = 2*M_PI;
    double overshoot = 0;

    ////////////////////////////////////////////////////////////

    ROS_INFO(" TMOVE : ===== BEGIN =====");

    // main loop
    if (enable_move)
    {
        while (ros::ok() && nh.param("run", true))
        {
            // update all topics
            ros::spinOnce();

            dt = ros::Time::now().toSec() - prev_time;
            if (dt == 0) // ros doesn't tick the time fast enough
                continue;
            prev_time += dt;

            ////////////////// MOTION CONTROLLER HERE //////////////////

            /* cmd_lin_vel_last = cmd_lin_vel;
            pos_err_last = pos_err;
            pos_err = dist_euc(pos_rbt.x, pos_rbt.y, target.x, target.y);
            pos_iterm += Ki_lin * pos_err * dt;
            cmd_lin_vel = Kp_lin * pos_err + pos_iterm + Kd_lin * (pos_err - pos_err_last) / dt; */

            cmd_lin_vel = 0;

            cmd_ang_vel_last = cmd_ang_vel;
            ang_err_last = ang_err;
            ang_err = atan2(target.y - pos_rbt.y, target.x - pos_rbt.x) - ang_rbt;
            ang_err = limit_angle(ang_err);

            /* cmd_lin_vel_factor = cos(ang_err);

            if (ang_err < -M_PI / 2)
            {
                // move in reverse
                ang_err += M_PI;
                // reverse = true;
            }

            else if (ang_err > M_PI / 2)
            {
                // move in reverse
                ang_err -= M_PI;
                // reverse = true;
            }

            else
            {
                // move forward
                // reverse = false;
                cmd_lin_vel_factor = pow(cos(ang_err), 2);
            }

            cmd_lin_vel *= cmd_lin_vel_factor;

            lin_acc = sat((cmd_lin_vel - cmd_lin_vel_last) / dt, max_lin_acc);
            cmd_lin_vel = sat(cmd_lin_vel_last + lin_acc * dt, max_lin_vel); */

            ang_iterm += Ki_ang * ang_err * dt;
            cmd_ang_vel = Kp_ang * ang_err + ang_iterm + Kd_ang * (ang_err - ang_err_last) / dt;

            /* ang_acc = sat((cmd_ang_vel - cmd_ang_vel_last) / dt, max_ang_acc);
            cmd_ang_vel = sat(cmd_ang_vel_last + ang_acc * dt, max_ang_vel);  */

            /* cmd_ang_vel = 0;

            if (pos_rbt.x > target.x) {
                cmd_lin_vel *= -1.0;
            }

            if (pos_rbt.x >= max_pos) {
                max_pos = pos_rbt.x;
            }

            if (pos_rbt.x >= 0.02 && !rise_timer_start) {
                rise_time_start = ros::Time::now().toSec();
                rise_timer_start = true;
            }
            else if (pos_rbt.x >= 0.18 && !rise_timer_end) {
                rise_time_end = ros::Time::now().toSec();
                rise_timer_end = true;
            } */

            if (ang_rbt < 0 && abs(ang_rbt) <= abs(max_pos)) {
                max_pos = ang_rbt;
            }

            if (ang_rbt >= M_PI*0.1 && !rise_timer_start) {
                rise_time_start = ros::Time::now().toSec();
                rise_timer_start = true;
            }
            else if (ang_rbt >= M_PI*0.9 && !rise_timer_end) {
                rise_time_end = ros::Time::now().toSec();
                rise_timer_end = true;
            }

            ////////////////////////////////////////////////////////////

            // publish speeds
            msg_cmd.linear.x = cmd_lin_vel;
            msg_cmd.angular.z = cmd_ang_vel;
            pub_cmd.publish(msg_cmd);

            // verbose
            if (verbose)
            {
                ROS_INFO(" TMOVE :  FV(%6.3f) AV(%6.3f)", cmd_lin_vel, cmd_ang_vel);
            }

            // wait for rate
            rate.sleep();
        }
    }

    // attempt to stop the motors (does not work if ros wants to shutdown)
    msg_cmd.linear.x = 0;
    msg_cmd.angular.z = 0;
    pub_cmd.publish(msg_cmd);

    // undershoot (negative overshoot)
    if (max_pos == 2*M_PI) {
        max_pos = ang_rbt;
        overshoot = max_pos-M_PI;
    }
    // overshoot
    else {
        overshoot = max_pos+M_PI;
    }

    // write to file
    // data_file << Kp_lin << "\t" << Kd_lin << "\t" << rise_time_end-rise_time_start << "\t" << max_pos-target.x << std::endl;
    data_file << Kp_ang << "\t" << Kd_ang << "\t" << rise_time_end-rise_time_start << "\t" << overshoot << std::endl;
    data_file.close();

    ROS_INFO(" TMOVE : ===== END =====");
    return 0;
}