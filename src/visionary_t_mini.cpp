//
// Copyright (c) 2023 SICK AG, Waldkirch
//
// SPDX-License-Identifier: Unlicense

#include <boost/thread.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <image_transport/image_transport.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <std_msgs/msg/byte_multi_array.hpp>
#include <atomic>
#include <chrono>
#include <csignal>
#include <memory>
#include <thread>

#include <diagnostic_updater/diagnostic_updater.hpp>
#include <diagnostic_updater/publisher.hpp>

#include "VisionaryControl.h"
#include "VisionaryDataStream.h"
#include "VisionaryTMiniData.h" // Header specific for the Time of Flight data

using namespace visionary;

std::shared_ptr<rclcpp::Node> gNode;

std::shared_ptr<VisionaryControl> gControl;

std::shared_ptr<VisionaryTMiniData> gDataHandler;

image_transport::Publisher                                  gPubDepth, gPubIntensity, gPubStatemap;
rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr  gPubCameraInfo;
rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr gPubPoints;

std::shared_ptr<diagnostic_updater::Updater>         updater;
std::shared_ptr<diagnostic_updater::TopicDiagnostic> gPubDepth_freq, gPubIntensity_freq, gPubStatemap_freq;
std::shared_ptr<diagnostic_updater::TopicDiagnostic> gPubCameraInfo_freq, gPubPoints_freq;

std::string gFrameId;
std::string gDeviceIdent;
std::string gRemoteDeviceIp;

bool        gEnableDepth, gEnableIntensity, gEnableStatemap, gEnablePoints;

boost::mutex gDataMtx;
bool         gReceive = true;

int gNumSubs = 0;

std::atomic<bool> gConnected{false}; // written by the receive thread, read by diagnostics

constexpr std::uint32_t kSessionTimeoutMs = 5000u;
constexpr std::uint16_t kDataPort         = 2114u;
constexpr auto          kRetryDelay       = std::chrono::seconds(1);
// longer than the 5 s socket timeout, so a single missed frame never triggers a reconnect
constexpr auto kFrameTimeout = std::chrono::seconds(10);

void diag_timer_cb()
{
  updater->force_update();
}

void driver_diagnostics(diagnostic_updater::DiagnosticStatusWrapper& stat)
{
  const bool connected = gConnected;
  if (connected)
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "driver running");
  else
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "no connection to camera");
  stat.add("frame_id", gFrameId);
  // gDeviceIdent is written once, before gConnected becomes true for the first time
  if (connected)
    stat.add("device_ident", gDeviceIdent);
  stat.add("NumSubscribers_CameraInfo", gPubCameraInfo->get_subscription_count());
  stat.add("gEnablePoints", gEnablePoints);
  if (gEnablePoints)
    stat.add("NumSubscribers_Points", gPubPoints->get_subscription_count());
  stat.add("gEnableDepth", gEnableDepth);
  if (gEnableDepth)
    stat.add("NumSubscribers_Depth", gPubDepth.getNumSubscribers());
  stat.add("gEnableIntensity", gEnableIntensity);
  if (gEnableIntensity)
    stat.add("NumSubscribers_Intensity", gPubIntensity.getNumSubscribers());
  stat.add("gEnableStatemap", gEnableStatemap);
  if (gEnableStatemap)
    stat.add("NumSubscribers_Statemap", gPubStatemap.getNumSubscribers());
}

void publishCameraInfo(std_msgs::msg::Header header, VisionaryTMiniData& dataHandler)
{
  sensor_msgs::msg::CameraInfo ci;
  ci.header = header;

  ci.height = dataHandler.getHeight();
  ci.width  = dataHandler.getWidth();

  ci.d.clear();
  ci.d.resize(5, 0);
  ci.d[0] = dataHandler.getCameraParameters().k1;
  ci.d[1] = dataHandler.getCameraParameters().k2;
  ci.d[2] = dataHandler.getCameraParameters().p1;
  ci.d[3] = dataHandler.getCameraParameters().p2;
  ci.d[4] = dataHandler.getCameraParameters().k3;

  for (int i = 0; i < 9; i++)
  {
    ci.k[i] = 0;
  }
  ci.k[0] = dataHandler.getCameraParameters().fx;
  ci.k[4] = dataHandler.getCameraParameters().fy;
  ci.k[2] = dataHandler.getCameraParameters().cx;
  ci.k[5] = dataHandler.getCameraParameters().cy;
  ci.k[8] = 1;

  for (int i = 0; i < 12; i++)
    ci.p[i] = 0; // data.getCameraParameters().cam2worldMatrix[i];
  // TODO:....
  ci.p[0]  = dataHandler.getCameraParameters().fx;
  ci.p[5]  = dataHandler.getCameraParameters().fy;
  ci.p[10] = 1;
  ci.p[2]  = dataHandler.getCameraParameters().cx;
  ci.p[6]  = dataHandler.getCameraParameters().cy;

  gPubCameraInfo->publish(ci);
}

void publishDepth(std_msgs::msg::Header header, VisionaryTMiniData& dataHandler)
{
  std::vector<uint16_t> vec = dataHandler.getDistanceMap();
  cv::Mat               m   = cv::Mat(dataHandler.getHeight(), dataHandler.getWidth(), CV_16UC1);
  memcpy(m.data, vec.data(), vec.size() * sizeof(uint16_t));
  sensor_msgs::msg::Image::SharedPtr msg =
    cv_bridge::CvImage(std_msgs::msg::Header(), sensor_msgs::image_encodings::TYPE_16UC1, m).toImageMsg();

  msg->header = header;
  gPubDepth.publish(msg);
}

void publishIntensity(std_msgs::msg::Header header, VisionaryTMiniData& dataHandler)
{
  std::vector<uint16_t> vec = dataHandler.getIntensityMap();
  cv::Mat               m   = cv::Mat(dataHandler.getHeight(), dataHandler.getWidth(), CV_16UC1);
  memcpy(m.data, vec.data(), vec.size() * sizeof(uint16_t));
  sensor_msgs::msg::Image::SharedPtr msg =
    cv_bridge::CvImage(std_msgs::msg::Header(), sensor_msgs::image_encodings::TYPE_16UC1, m).toImageMsg();

  msg->header = header;
  gPubIntensity.publish(msg);
}

void publishStateMap(std_msgs::msg::Header header, VisionaryTMiniData& dataHandler)
{
  std::vector<uint16_t> vec = dataHandler.getStateMap();
  cv::Mat               m   = cv::Mat(dataHandler.getHeight(), dataHandler.getWidth(), CV_16UC1);
  memcpy(m.data, vec.data(), vec.size() * sizeof(uint16_t));
  sensor_msgs::msg::Image::SharedPtr msg =
    cv_bridge::CvImage(std_msgs::msg::Header(), sensor_msgs::image_encodings::TYPE_16UC1, m).toImageMsg();

  msg->header = header;
  gPubStatemap.publish(msg);
}

void publishPointCloud(std_msgs::msg::Header header, VisionaryTMiniData& dataHandler)
{
  typedef sensor_msgs::msg::PointCloud2 PointCloud;

  // Allocate new point cloud message
  PointCloud::SharedPtr cloudMsg(new PointCloud);
  cloudMsg->header       = header;
  cloudMsg->height       = dataHandler.getHeight();
  cloudMsg->width        = dataHandler.getWidth();
  cloudMsg->is_dense     = false;
  cloudMsg->is_bigendian = false;

  cloudMsg->fields.resize(5);
  cloudMsg->fields[0].name = "x";
  cloudMsg->fields[1].name = "y";
  cloudMsg->fields[2].name = "z";
  cloudMsg->fields[3].name = "intensity";
  int offset               = 0;
  for (size_t d = 0; d < 3; ++d, offset += sizeof(float))
  {
    cloudMsg->fields[d].offset   = offset;
    cloudMsg->fields[d].datatype = int(sensor_msgs::msg::PointField::FLOAT32);
    cloudMsg->fields[d].count    = 1;
  }

  cloudMsg->fields[3].offset   = offset;
  cloudMsg->fields[3].datatype = int(sensor_msgs::msg::PointField::UINT16);
  cloudMsg->fields[3].count    = 1;
  offset += sizeof(uint16_t);

  cloudMsg->point_step = offset;
  cloudMsg->row_step   = cloudMsg->point_step * cloudMsg->width;
  cloudMsg->data.resize(cloudMsg->height * cloudMsg->row_step);

  std::vector<PointXYZ> pointCloud;
  dataHandler.generatePointCloud(pointCloud);
  dataHandler.transformPointCloud(pointCloud);

  // simple copy to create a XYZ point cloud
  // memcpy(&cloud_msg->data[0], &pointCloud[0], pointCloud.size()*sizeof(PointXYZ));

  std::vector<uint16_t>::const_iterator itIntens  = dataHandler.getIntensityMap().begin();
  std::vector<PointXYZ>::const_iterator itPC      = pointCloud.begin();
  size_t                                cloudSize = dataHandler.getHeight() * dataHandler.getWidth();
  for (size_t index = 0; index < cloudSize; ++index, ++itIntens, ++itPC)
  {
    memcpy(&cloudMsg->data[index * cloudMsg->point_step + cloudMsg->fields[0].offset], &*itPC, sizeof(PointXYZ));
    memcpy(&cloudMsg->data[index * cloudMsg->point_step + cloudMsg->fields[3].offset], &*itIntens, sizeof(uint16_t));
  }
  gPubPoints->publish(*cloudMsg);
}

void publish_frame(VisionaryTMiniData& dataHandler)
{
  bool publishedAnything = false;

  std_msgs::msg::Header header;
  header.stamp    = gNode->now();
  header.frame_id = gFrameId;

  if (gPubCameraInfo->get_subscription_count() > 0)
  {
    publishedAnything = true;
    publishCameraInfo(header, dataHandler);
    // gPubCameraInfo_freq->tick(header.stamp);
  }
  if (gEnableDepth && gPubDepth.getNumSubscribers() > 0)
  {
    publishedAnything = true;
    publishDepth(header, dataHandler);
    // gPubDepth_freq->tick(header.stamp);
  }
  if (gEnableIntensity && gPubIntensity.getNumSubscribers() > 0)
  {
    publishedAnything = true;
    publishIntensity(header, dataHandler);
    // gPubIntensity_freq->tick(header.stamp);
  }
  if (gEnableStatemap && gPubStatemap.getNumSubscribers() > 0)
  {
    publishedAnything = true;
    publishStateMap(header, dataHandler);
    // gPubStatemap_freq->tick(header.stamp);
  }
  if (gEnablePoints && gPubPoints->get_subscription_count() > 0)
  {
    publishedAnything = true;
    publishPointCloud(header, dataHandler);
    // gPubPoints_freq->tick(header.stamp);
  }

  if (publishedAnything)
  {
    gPubCameraInfo_freq->tick(header.stamp);
    if (gEnableDepth)
      gPubDepth_freq->tick(header.stamp);
    if (gEnableIntensity)
      gPubIntensity_freq->tick(header.stamp);
    if (gEnableStatemap)
      gPubStatemap_freq->tick(header.stamp);
    if (gEnablePoints)
      gPubPoints_freq->tick(header.stamp);
  }
  else
  {
    RCLCPP_DEBUG(gNode->get_logger(), "Nothing published");
  }
}

void thr_publish_frame()
{
  gDataMtx.lock();
  publish_frame(*gDataHandler);
  gDataMtx.unlock();
}

void disconnectCamera(VisionaryDataStream& dataStream)
{
  gConnected = false;
  gControl->stopAcquisition();
  gControl->close();
  dataStream.close();
}

// Opens control and data channel and starts the acquisition.
// Returns nullptr on success, otherwise the step that failed.
const char* openCamera(VisionaryDataStream& dataStream)
{
  // autoReconnect off: this node reconnects itself, the library's retry inside a command
  // would leave a dangling control session if the camera is unreachable
  if (!gControl->open(VisionaryControl::ProtocolType::COLA_2, gRemoteDeviceIp, kSessionTimeoutMs, false))
    return "opening the control channel";
  // Tell the device to send blob data on the data channel.
  if (!gControl->getDataStreamConfig())
    return "configuring the data stream";
  // To be sure the acquisition is currently stopped.
  gControl->stopAcquisition();
  if (!dataStream.open(gRemoteDeviceIp.c_str(), kDataPort))
    return "opening the data channel";
  if (gDeviceIdent.empty())
    gDeviceIdent = gControl->getDeviceIdent();
  if (!gControl->startAcquisition())
    return "starting the acquisition";
  return nullptr;
}

bool connectCamera(VisionaryDataStream& dataStream)
{
  if (const char* failedStep = openCamera(dataStream))
  {
    RCLCPP_ERROR_THROTTLE(
      gNode->get_logger(), *gNode->get_clock(), 30000, "Connecting to the camera failed while %s", failedStep);
    disconnectCamera(dataStream); // clean up a partially opened connection
    return false;
  }
  gConnected = true;
  RCLCPP_INFO(gNode->get_logger(), "Connected with Visionary-T Mini");
  return true;
}

// Connects to the camera, receives frames and reconnects if they stop.
void thr_receive_frame(std::shared_ptr<VisionaryDataStream> pDataStream,
                       std::shared_ptr<VisionaryTMiniData>  pDataHandler)
{
  // steady_clock: must not jump when the system time is changed
  auto lastFrameTime = std::chrono::steady_clock::now();

  while (gReceive)
  {
    if (!gConnected)
    {
      if (!connectCamera(*pDataStream))
      {
        std::this_thread::sleep_for(kRetryDelay);
        continue;
      }
      lastFrameTime = std::chrono::steady_clock::now();
    }

    if (!pDataStream->getNextFrame())
    {
      if (std::chrono::steady_clock::now() - lastFrameTime > kFrameTimeout)
      {
        RCLCPP_WARN(gNode->get_logger(), "No frame for %ld s, reconnecting", kFrameTimeout.count());
        disconnectCamera(*pDataStream);
      }
      else
      {
        // a closed socket fails immediately, do not spin on it
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      continue;
    }
    lastFrameTime = std::chrono::steady_clock::now();

    if (gDataMtx.try_lock())
    {
      gDataHandler = pDataHandler;
      gDataMtx.unlock();
      boost::thread thr(&thr_publish_frame);
    }
    else
      RCLCPP_INFO(gNode->get_logger(), "skipping frame with number %d", pDataHandler->getFrameNum());
  }

  if (gConnected)
    disconnectCamera(*pDataStream);
}

void _on_new_subscriber()
{
  gNumSubs++;
  RCLCPP_DEBUG(gNode->get_logger(), "Got new subscriber, total amount of subscribers: %d", gNumSubs);
  if (gControl)
    gControl->startAcquisition();
}

void _on_subscriber_disconnected()
{
  gNumSubs--;
  RCLCPP_DEBUG(gNode->get_logger(), "Subscriber disconnected, total amount of subscribers: %d", gNumSubs);
}

// Releases the global ROS objects while the middleware is still up, otherwise their
// destructors run during static destruction and abort the process.
void releaseRosObjects()
{
  gDataMtx.lock(); // let a running publish thread finish
  gPubCameraInfo_freq.reset();
  gPubDepth_freq.reset();
  gPubIntensity_freq.reset();
  gPubStatemap_freq.reset();
  gPubPoints_freq.reset();
  updater.reset();
  gPubCameraInfo.reset();
  gPubPoints.reset();
  gPubDepth.shutdown();
  gPubIntensity.shutdown();
  gPubStatemap.shutdown();
  gDataMtx.unlock();
  gNode.reset();
}

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  std::signal(SIGPIPE, SIG_IGN); // writing to a dead camera connection must not kill the node
  gNode = std::make_shared<rclcpp::Node>("sick_visionary_t_mini");

  // default parameters
  gRemoteDeviceIp = "192.168.1.10";
  gFrameId        = "camera";

  gNode->declare_parameter<std::string>("remote_device_ip", gRemoteDeviceIp);
  gNode->declare_parameter<std::string>("frame_id", gFrameId);
  gNode->declare_parameter<bool>("enable_depth", true);
  gNode->declare_parameter<bool>("enable_intensity", true);
  gNode->declare_parameter<bool>("enable_statemap", true);
  gNode->declare_parameter<bool>("enable_points", true);
  gNode->declare_parameter<double>("desired_frequency", 15.0);

  gNode->get_parameter("frame_id", gFrameId);
  gNode->get_parameter("enable_depth", gEnableDepth);
  gNode->get_parameter("enable_intensity", gEnableIntensity);
  gNode->get_parameter("enable_statemap", gEnableStatemap);
  gNode->get_parameter("enable_points", gEnablePoints);
  gNode->get_parameter("remote_device_ip", gRemoteDeviceIp);

  std::shared_ptr<VisionaryTMiniData>  pDataHandler = std::make_shared<VisionaryTMiniData>();
  std::shared_ptr<VisionaryDataStream> pDataStream  = std::make_shared<VisionaryDataStream>(pDataHandler);
  gControl                                          = std::make_shared<VisionaryControl>();

  RCLCPP_INFO(gNode->get_logger(), "Connecting to device at %s", gRemoteDeviceIp.c_str());

  // publishers and diagnostics exist even while the camera is unreachable
  image_transport::ImageTransport it(gNode);
  gPubCameraInfo = gNode->create_publisher<sensor_msgs::msg::CameraInfo>("camera_info", 1);
  if (gEnableDepth)
    gPubDepth = it.advertise("depth", 1);
  if (gEnablePoints)
    gPubPoints = gNode->create_publisher<sensor_msgs::msg::PointCloud2>("points", 2);
  if (gEnableIntensity)
    gPubIntensity = it.advertise("intensity", 1);
  if (gEnableStatemap)
    gPubStatemap = it.advertise("statemap", 1);

  // diagnostics
  updater.reset(new diagnostic_updater::Updater(gNode));
  updater->setHardwareID(gNode->get_namespace());
  updater->add("driver", driver_diagnostics);

  double desiredFreq; // device max freq is 30FPS
  gNode->get_parameter("desired_frequency", desiredFreq);
  double min_freq = desiredFreq * 0.9;
  double max_freq = desiredFreq * 1.1;

  gPubCameraInfo_freq.reset(
    new diagnostic_updater::TopicDiagnostic("camera_info",
                                            *updater,
                                            diagnostic_updater::FrequencyStatusParam(&min_freq, &max_freq),
                                            diagnostic_updater::TimeStampStatusParam()));
  if (gEnableDepth)
    gPubDepth_freq.reset(
      new diagnostic_updater::TopicDiagnostic("depth",
                                              *updater,
                                              diagnostic_updater::FrequencyStatusParam(&min_freq, &max_freq),
                                              diagnostic_updater::TimeStampStatusParam()));
  if (gEnablePoints)
    gPubPoints_freq.reset(
      new diagnostic_updater::TopicDiagnostic("points",
                                              *updater,
                                              diagnostic_updater::FrequencyStatusParam(&min_freq, &max_freq),
                                              diagnostic_updater::TimeStampStatusParam()));
  if (gEnableIntensity)
    gPubIntensity_freq.reset(
      new diagnostic_updater::TopicDiagnostic("intensity",
                                              *updater,
                                              diagnostic_updater::FrequencyStatusParam(&min_freq, &max_freq),
                                              diagnostic_updater::TimeStampStatusParam()));
  if (gEnableStatemap)
    gPubStatemap_freq.reset(
      new diagnostic_updater::TopicDiagnostic("statemap",
                                              *updater,
                                              diagnostic_updater::FrequencyStatusParam(&min_freq, &max_freq),
                                              diagnostic_updater::TimeStampStatusParam()));

  auto timer = gNode->create_wall_timer(std::chrono::seconds(1), &diag_timer_cb);

  // start receiver thread for camera images
  boost::thread rec_thr(boost::bind(&thr_receive_frame, pDataStream, pDataHandler));

  // wait til end of exec.
  rclcpp::spin(gNode);

  gReceive = false;
  rec_thr.join();

  releaseRosObjects();
  rclcpp::shutdown();

  return 0;
}
