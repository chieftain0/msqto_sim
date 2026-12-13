// MSQTO live adapter for the ORIGINAL sparse-gslam (Zhou et al., IROS 2022,
// https://github.com/shiftlab-nanodrone/sparse-gslam, MIT licence).
//
// The original only ships an offline runner (src/log_runner.cpp: reads a log file). This node
// makes exactly the same calls on the original's UNCHANGED library (MulticloudConverter,
// ls_extractor::LineSegmentExtractor, Drone, SubmapLoopCloser), in the same order as
// log_runner's realtime mode, but takes the frames live from our flight code and sends the
// corrected pose back. Transport: ZeroMQ (libzmq C API):
//
//   frames in   PULL  tcp://*:5600   one message per frame, little-endian:
//                                    float64 t, x, y, yaw (odometry, rad), then scan_size x float32
//                                    ranges (the ring of config/slam.yaml; >= range_max = no return)
//   poses out   PUB   tcp://*:5601   float64 t, x, y, yaw: the original's corrected pose for the
//                                    frame of time t: /corrected_pose with the loop-closure
//                                    correction applied, as in its log_runner output (below);
//                                    then float64 keyframes, accepted loop closures, and the
//                                    index of the last keyframe the pose graph was optimised up
//                                    to (0 = never): diagnostics, read from the original's state
//
// Loop closing runs in its own thread, as in log_runner's realtime mode. Parameters: the
// same ~slam and ~line_extractor rosparams as log_runner (live.launch loads config/*.yaml).
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/LaserScan.h>
#include <tf/transform_datatypes.h>
#include <zmq.h>

#include <boost/thread/locks.hpp>
#include <boost/thread/shared_mutex.hpp>

#include <atomic>
#include <cmath>
#include <cstring>
#include <iostream>
#include <thread>
#include <vector>

#include "drone.h"
#include "ls_extractor/impl/smc.h"
#include "ls_extractor/ros_utils.h"
#include "multicloud2.h"

int main(int argc, char** argv) {
    ros::init(argc, argv, "msqto_live");
    ros::NodeHandle nh;
    XmlRpc::XmlRpcValue slam_config, ls_config;
    ros::param::get("~slam", slam_config);
    ros::param::get("~line_extractor", ls_config);
    const int scan_size = slam_config["scan_size"];
    const float range_max = (double)slam_config["range_max"];

    // as log_runner: converter (multiscan), line extractor, Drone
    MulticloudConverter pc_converter(nh, slam_config);
    for (int j = 0; j < scan_size; j++) {  // log_runner fills this table per frame; ours is fixed
        float angle = pc_converter.scan.angle_min + pc_converter.scan.angle_increment * j;
        pc_converter.table[j].cos_v = cos(angle);
        pc_converter.table[j].sin_v = sin(angle);
    }
    ls_extractor::LineSegmentExtractor extractor;
    ls_extractor::parseParams(extractor.params, ls_config);
    Drone drone(nh, slam_config);  // needs the map -> odom transform (live.launch publishes it)

    void* ctx = zmq_ctx_new();
    void* frames_in = zmq_socket(ctx, ZMQ_PULL);
    void* poses_out = zmq_socket(ctx, ZMQ_PUB);
    if (zmq_bind(frames_in, "tcp://*:5600") || zmq_bind(poses_out, "tcp://*:5601")) {
        std::cerr << "zmq_bind failed: " << zmq_strerror(zmq_errno()) << std::endl;
        return 1;
    }
    int timeout_ms = 100;
    zmq_setsockopt(frames_in, ZMQ_RCVTIMEO, &timeout_ms, sizeof(timeout_ms));

    // loop closing in the background (log_runner, realtime mode)
    std::atomic<bool> running{true};
    std::thread lc_thread([&]() {
        while (running) {
            drone.loop_closer.precompute();
            drone.loop_closer.match();
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    });

    DeltaVector deltas;
    g2o::SE2 last_pose(NAN, NAN, NAN);
    ros::Time last_stamp;
    nav_msgs::Odometry odometry;
    odometry.header.frame_id = "odom";
    odometry.child_frame_id = "base_link";
    const size_t frame_bytes = 4 * sizeof(double) + scan_size * sizeof(float);
    std::vector<char> buf(frame_bytes + 64);
    long frames = 0;
    std::cout << "msqto_live: waiting for frames on tcp://*:5600 (" << scan_size << " beams)" << std::endl;

    while (ros::ok()) {
        int n = zmq_recv(frames_in, buf.data(), buf.size(), 0);
        ros::spinOnce();
        if (n < 0)
            continue;  // timeout
        if ((size_t)n != frame_bytes) {
            std::cerr << "msqto_live: frame of " << n << " bytes, expected " << frame_bytes << std::endl;
            continue;
        }
        double head[4];
        std::memcpy(head, buf.data(), sizeof(head));
        const float* ranges = reinterpret_cast<const float*>(buf.data() + sizeof(head));
        const double t = head[0];
        g2o::SE2 cur_pose(head[1], head[2], head[3]);

        // ---- the body of log_runner's per-frame callback ----
        odometry.header.stamp = ros::Time(t);
        if (!std::isnan(last_pose[0]))
            deltas.push_back({odometry.header.stamp.toSec() - last_stamp.toSec(), last_pose.inverse() * cur_pose});
        last_pose = cur_pose;
        last_stamp = odometry.header.stamp;

        tf::Transform current_scan_tf;
        current_scan_tf.getOrigin().setValue(cur_pose[0], cur_pose[1], 0.0);
        current_scan_tf.getBasis().setRPY(0.0, 0.0, cur_pose[2]);
        odometry.pose.pose.position.x = cur_pose[0];
        odometry.pose.pose.position.y = cur_pose[1];
        odometry.pose.pose.position.z = 0.0;
        tf::quaternionTFToMsg(current_scan_tf.getRotation(), odometry.pose.pose.orientation);
        for (int j = 0; j < scan_size; j++)
            pc_converter.scan.ranges[j] = std::min(ranges[j], range_max);

        if (pc_converter.update(odometry.header.stamp, deltas, current_scan_tf)) {
            extractor.extract_lines(pc_converter.pcv);
            drone.msgCallback(extractor.segments, odometry, pc_converter.scan);
            // ---- end of log_runner's callback; send the corrected pose back (msgCallback sets
            // it for this frame from the 2nd call on: the 1st only creates the fixed start pose)
            if (drone.cor_pose_msg.header.stamp == odometry.header.stamp) {
                const auto& p = drone.cor_pose_msg.pose;
                tf::Quaternion q;
                tf::quaternionMsgToTF(p.orientation, q);
                g2o::SE2 cor(p.position.x, p.position.y, tf::getYaw(q));
                // /corrected_pose comes from the landmark graph only: an accepted loop closure
                // optimises the POSE graph and merely re-anchors the landmark graph, so its
                // correction never reaches /corrected_pose. The original applies it where it
                // writes its trajectory (log_runner, write_result_odom: the pose-graph estimate
                // of the last optimised keyframe, then the landmark graph's motion since; the
                // same transform is trans_pre in SubmapLoopCloser::match). Do the same here.
                double keyframes = 0, closures = 0, opt_index = 0;
                {
                    boost::shared_lock<boost::shared_mutex> lm_lock(drone.lm_graph.mu);
                    boost::shared_lock<boost::shared_mutex> pg_lock(drone.pose_graph.mu);
                    const int k = drone.loop_closer.last_opt_pose_index;
                    keyframes = drone.lm_graph.poses.size();
                    closures = drone.pose_graph.closures.size();
                    opt_index = k;
                    if (k >= 1 && k <= (int)drone.lm_graph.poses.size() && k <= (int)drone.pose_graph.poses.size())
                        cor = drone.pose_graph.poses[k - 1].pose.estimate() *
                              drone.lm_graph.poses[k - 1].pose.estimate().inverse() * cor;
                }
                double out[7] = {t, cor[0], cor[1], cor[2], keyframes, closures, opt_index};
                zmq_send(poses_out, out, sizeof(out), ZMQ_DONTWAIT);
            }
        }
        if (++frames % 75 == 0)
            std::cout << "msqto_live: " << frames << " frames, " << drone.lm_graph.poses.size()
                      << " keyframes, " << drone.pose_graph.closures.size() << " loop closures" << std::endl;
    }
    running = false;
    lc_thread.join();
    zmq_close(frames_in);
    zmq_close(poses_out);
    zmq_ctx_destroy(ctx);
    return 0;
}
