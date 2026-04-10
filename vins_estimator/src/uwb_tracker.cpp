/*******************************************************
 * uwb_tracker.cpp
 *
 * A ROS node that subscribes to UWB range measurements
 * (uwb_driver/UwbRange) and aligns them with VINS stereo
 * image timestamps using nearest-neighbor interpolation.
 *
 * NTU VIRAL dataset specifics:
 *   - 3 ground anchors: responder_id 100, 101, 102
 *   - 2 onboard modules: requester_id 200, 201
 *   - 2 antennas per module: antenna 0(A), 1(B)
 *   - Unique receiver = (requester_id, antenna)
 *   - rqst_antenna_offset = body-frame UWB antenna extrinsic
 *
 * Author: Jiaqi Cheng
 *******************************************************/

#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/PointCloud.h>
#include <sensor_msgs/ChannelFloat32.h>
#include <std_msgs/Header.h>
#include <uwb_driver/UwbRange.h>

#include <mutex>
#include <deque>
#include <map>
#include <tuple>
#include <cmath>
#include <vector>
#include <string>

// ===================== Data Structures ===================

struct UwbMeas
{
    double    timestamp;
    uint8_t   anchor_id;      // responder_id  (100, 101, 102)
    uint8_t   tag_id;         // requester_id  (200, 201)
    uint8_t   antenna;        // antenna       (0=A, 1=B)
    float     distance;
    float     distance_err;

    // Ground anchor world-frame position
    double    anchor_x, anchor_y, anchor_z;

    // Onboard UWB antenna offset in body frame (from rqst_antenna_offset)
    double    offset_x, offset_y, offset_z;
};

// Unique receiver key: (anchor_id, tag_id, antenna)
using ReceiverKey = std::tuple<uint8_t, uint8_t, uint8_t>;

// ===================== Global State ======================

std::mutex              g_mtx;
std::deque<UwbMeas>     g_uwb_buf;
std::deque<double>      g_img_ts_buf;

ros::Publisher          g_pub_synced;

double                  g_sync_tol = 0.05;
static const size_t     UWB_BUF_MAX = 2000;

// ===================== Callbacks =========================

void uwbCallback(const uwb_driver::UwbRange::ConstPtr &msg)
{
    UwbMeas m;
    m.timestamp    = msg->header.stamp.toSec();
    m.anchor_id    = msg->responder_id;
    m.tag_id       = msg->requester_id;
    m.antenna      = msg->antenna;
    m.distance     = msg->distance;
    m.distance_err = msg->distance_err;

    // Anchor global position
    m.anchor_x     = msg->responder_location.x;
    m.anchor_y     = msg->responder_location.y;
    m.anchor_z     = msg->responder_location.z;

    // Antenna body-frame extrinsic — extracted directly from driver
    m.offset_x     = msg->rqst_antenna_offset.x;
    m.offset_y     = msg->rqst_antenna_offset.y;
    m.offset_z     = msg->rqst_antenna_offset.z;

    std::lock_guard<std::mutex> lk(g_mtx);
    g_uwb_buf.push_back(m);
    while (g_uwb_buf.size() > UWB_BUF_MAX)
        g_uwb_buf.pop_front();
}

void imgCallback(const sensor_msgs::Image::ConstPtr &msg)
{
    std::lock_guard<std::mutex> lk(g_mtx);
    g_img_ts_buf.push_back(msg->header.stamp.toSec());
}

// ===================== Sync Logic ========================
//
// Only pop image timestamp when UWB buffer covers the full
// sync window (back >= t_img + tol).  Lock held only during
// snapshot; matching and publish are lock-free.

void syncAndPublish()
{
    while (true)
    {
        double t_img = 0.0;
        std::deque<UwbMeas> uwb_snapshot;

        // --- Critical section: peek, snapshot, pop ---
        {
            std::lock_guard<std::mutex> lk(g_mtx);

            if (g_img_ts_buf.empty())
                return;

            t_img = g_img_ts_buf.front();

            // Wait until UWB has caught up past the sync window
            if (g_uwb_buf.empty() ||
                g_uwb_buf.back().timestamp < t_img + g_sync_tol)
            {
                return;
            }

            g_img_ts_buf.pop_front();

            // Snapshot relevant window
            for (const auto &m : g_uwb_buf)
            {
                if (m.timestamp < t_img - g_sync_tol)
                    continue;
                if (m.timestamp > t_img + g_sync_tol)
                    break;
                uwb_snapshot.push_back(m);
            }

            // Purge stale entries
            while (!g_uwb_buf.empty() &&
                   g_uwb_buf.front().timestamp < t_img - g_sync_tol)
            {
                g_uwb_buf.pop_front();
            }
        }
        // --- End critical section ---

        // Best match per (anchor, tag, antenna) — lock-free
        std::map<ReceiverKey, UwbMeas> best;
        for (const auto &m : uwb_snapshot)
        {
            double dt = std::fabs(m.timestamp - t_img);
            auto key = std::make_tuple(m.anchor_id, m.tag_id, m.antenna);
            auto it = best.find(key);
            if (it == best.end() ||
                dt < std::fabs(it->second.timestamp - t_img))
            {
                best[key] = m;
            }
        }

        if (best.empty())
            continue;

        // Build & publish PointCloud — lock-free
        sensor_msgs::PointCloud cloud;
        cloud.header.stamp    = ros::Time(t_img);
        cloud.header.frame_id = "body";

        sensor_msgs::ChannelFloat32 ch_id, ch_dist, ch_err;
        sensor_msgs::ChannelFloat32 ch_ax, ch_ay, ch_az;
        sensor_msgs::ChannelFloat32 ch_tag_id, ch_antenna;
        sensor_msgs::ChannelFloat32 ch_ox, ch_oy, ch_oz;

        ch_id.name      = "anchor_id";
        ch_dist.name    = "distance";
        ch_err.name     = "distance_err";
        ch_ax.name      = "anchor_x";
        ch_ay.name      = "anchor_y";
        ch_az.name      = "anchor_z";
        ch_tag_id.name  = "tag_id";
        ch_antenna.name = "antenna";
        ch_ox.name      = "offset_x";
        ch_oy.name      = "offset_y";
        ch_oz.name      = "offset_z";

        for (const auto &kv : best)
        {
            const UwbMeas &m = kv.second;

            geometry_msgs::Point32 pt;
            pt.x = static_cast<float>(m.anchor_x);
            pt.y = static_cast<float>(m.anchor_y);
            pt.z = static_cast<float>(m.anchor_z);
            cloud.points.push_back(pt);

            ch_id.values.push_back(static_cast<float>(m.anchor_id));
            ch_dist.values.push_back(m.distance);
            ch_err.values.push_back(m.distance_err);
            ch_ax.values.push_back(static_cast<float>(m.anchor_x));
            ch_ay.values.push_back(static_cast<float>(m.anchor_y));
            ch_az.values.push_back(static_cast<float>(m.anchor_z));
            ch_tag_id.values.push_back(static_cast<float>(m.tag_id));
            ch_antenna.values.push_back(static_cast<float>(m.antenna));
            ch_ox.values.push_back(static_cast<float>(m.offset_x));
            ch_oy.values.push_back(static_cast<float>(m.offset_y));
            ch_oz.values.push_back(static_cast<float>(m.offset_z));
        }

        cloud.channels = {ch_id, ch_dist, ch_err,
                          ch_ax, ch_ay, ch_az,
                          ch_tag_id, ch_antenna,
                          ch_ox, ch_oy, ch_oz};

        g_pub_synced.publish(cloud);

        ROS_INFO_THROTTLE(5.0,
            "[UWB Tracker] Synced %lu pairs @ t=%.3f",
            best.size(), t_img);
    }
}

// ===================== Main ==============================

int main(int argc, char **argv)
{
    ros::init(argc, argv, "uwb_tracker");
    ros::NodeHandle nh("~");

    std::string uwb_topic, img_topic, out_topic;

    nh.param<std::string>("uwb_topic", uwb_topic, "/uwb_endorange_info");
    nh.param<std::string>("img_topic", img_topic,  "/left/image_raw");
    nh.param<std::string>("out_topic", out_topic,  "/uwb_tracker/synced");
    nh.param<double>("sync_tolerance", g_sync_tol, 0.05);

    ROS_INFO("[UWB Tracker] UWB   topic : %s", uwb_topic.c_str());
    ROS_INFO("[UWB Tracker] Image topic : %s", img_topic.c_str());
    ROS_INFO("[UWB Tracker] Output topic: %s", out_topic.c_str());
    ROS_INFO("[UWB Tracker] Sync tol    : %.3f s", g_sync_tol);

    ros::Subscriber sub_uwb = nh.subscribe(uwb_topic, 500, uwbCallback,
                                           ros::TransportHints().tcpNoDelay());
    ros::Subscriber sub_img = nh.subscribe(img_topic, 100, imgCallback);

    g_pub_synced = nh.advertise<sensor_msgs::PointCloud>(out_topic, 100);

    ros::Rate rate(50);
    while (ros::ok())
    {
        ros::spinOnce();
        syncAndPublish();
        rate.sleep();
    }

    return 0;
}
