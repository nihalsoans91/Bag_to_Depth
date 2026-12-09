// Saves timestamp-synchronized RGB + depth pairs from live topics (or `rosbag play`).
// Each pair gets the same index: rgb/rgb_N.jpg <-> depth/depth_N.png (16-bit, mm),
// and a row in associations.csv with both header stamps.
#include <bag2rgbdepth.h>

#include <cmath>
#include <cstdio>
#include <iomanip>
#include <sstream>
#include <sys/stat.h>

namespace {
std::string g_out_dir = ".";
uint64_t g_pairs = 0;
std::ofstream g_csv;

std::string stampStr(const ros::Time& t)
{
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%u.%09u", t.sec, t.nsec);
    return buf;
}

void mkdirP(const std::string& path)
{
    std::string partial;
    std::stringstream ss(path);
    std::string part;
    if (!path.empty() && path[0] == '/') partial = "/";
    while (std::getline(ss, part, '/')) {
        if (part.empty()) continue;
        partial += part + "/";
        mkdir(partial.c_str(), 0755);
    }
}

// Depth as uint16 millimetres. 32FC1 is metres with NaN for invalid.
cv::Mat depthToMM(const cv_bridge::CvImageConstPtr& d)
{
    if (d->encoding == sensor_msgs::image_encodings::TYPE_32FC1) {
        cv::Mat clean = d->image.clone();
        cv::patchNaNs(clean, 0.0);
        cv::Mat mm;
        clean.convertTo(mm, CV_16UC1, 1000.0);  // saturates to [0, 65535]
        return mm;
    }
    if (d->image.type() == CV_16UC1) return d->image;
    cv::Mat mm;
    d->image.convertTo(mm, CV_16UC1);
    return mm;
}
}  // namespace

void RGBDCallback(const sensor_msgs::ImageConstPtr& rgb_msg,
                  const sensor_msgs::ImageConstPtr& depth_msg)
{
    cv_bridge::CvImageConstPtr rgb, depth;
    try {
        rgb = cv_bridge::toCvShare(rgb_msg, sensor_msgs::image_encodings::BGR8);
        depth = cv_bridge::toCvShare(depth_msg);
    } catch (cv_bridge::Exception& e) {
        ROS_ERROR("cv_bridge exception: %s", e.what());
        return;
    }

    const std::string n = std::to_string(g_pairs);
    cv::imwrite(g_out_dir + "/rgb/rgb_" + n + ".jpg", rgb->image);
    cv::imwrite(g_out_dir + "/depth/depth_" + n + ".png", depthToMM(depth));

    const double dt_ms = (depth_msg->header.stamp - rgb_msg->header.stamp).toSec() * 1e3;
    g_csv << n << "," << stampStr(rgb_msg->header.stamp) << ","
          << stampStr(depth_msg->header.stamp) << "," << std::fixed << std::setprecision(3)
          << dt_ms << ",rgb/rgb_" << n << ".jpg,depth/depth_" << n << ".png\n";
    g_csv.flush();

    ++g_pairs;
    ROS_INFO_THROTTLE(2.0, "Saved %lu synchronized pairs (last dt %.2f ms)",
                      (unsigned long)g_pairs, dt_ms);
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "bag2rgbdepth");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    // Accept both the old global param and a private one.
    if (!pnh.getParam("folder_extract_location", g_out_dir))
        nh.param<std::string>("folder_extract_location", g_out_dir, ".");
    std::string rgb_topic, depth_topic;
    double slop;
    int queue;
    pnh.param<std::string>("rgb_topic", rgb_topic, "/camera/rgb/image_raw");
    pnh.param<std::string>("depth_topic", depth_topic, "/camera/depth_registered/image_raw");
    pnh.param("slop", slop, 0.02);
    pnh.param("queue_size", queue, 30);

    mkdirP(g_out_dir + "/rgb");
    mkdirP(g_out_dir + "/depth");
    g_csv.open(g_out_dir + "/associations.csv");
    g_csv << "index,rgb_stamp,depth_stamp,dt_ms,rgb_file,depth_file\n";

    message_filters::Subscriber<sensor_msgs::Image> rgb_sub(nh, rgb_topic, queue);
    message_filters::Subscriber<sensor_msgs::Image> depth_sub(nh, depth_topic, queue);
    message_filters::Synchronizer<RGBDSyncPolicy> sync(RGBDSyncPolicy(queue), rgb_sub, depth_sub);
    sync.setMaxIntervalDuration(ros::Duration(slop));
    sync.registerCallback(boost::bind(&RGBDCallback, _1, _2));

    ROS_INFO("Syncing %s + %s (max dt %.3fs) -> %s", rgb_topic.c_str(), depth_topic.c_str(),
             slop, g_out_dir.c_str());
    ros::spin();

    ROS_INFO("Done. Saved %lu synchronized RGB+depth pairs.", (unsigned long)g_pairs);
    return 0;
}
