#include <algorithm>
#include <cmath>
#include <random>
#include <string>
#include <vector>
#include <cv_bridge/cv_bridge.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <rgbd_perception_msgs/msg/obstacle3_d_array.hpp>

struct Box { double x,y,z,sx,sy,sz; cv::Vec3b color; };
class SyntheticPublisher : public rclcpp::Node {
 public:
  SyntheticPublisher():Node("synthetic_rgbd_publisher") {
    width_=declare_parameter("width",320);height_=declare_parameter("height",240);fps_=declare_parameter("fps",10.0);scene_=declare_parameter("scene",std::string("multi_obstacle"));frame_=declare_parameter("frame_id",std::string("camera_link"));seed_=declare_parameter("seed",42);
    if(width_<16||height_<16||fps_<=0)throw std::invalid_argument("Invalid synthetic image dimensions or fps");
    const std::vector<std::string> valid_scenes{"single_obstacle","multi_obstacle","noisy_depth","partial_occlusion"};
    if(std::find(valid_scenes.begin(),valid_scenes.end(),scene_)==valid_scenes.end())throw std::invalid_argument("Unknown synthetic scene: "+scene_);
    fx_=declare_parameter("fx",280.0);fy_=declare_parameter("fy",280.0);cx_=declare_parameter("cx",(width_-1)/2.0);cy_=declare_parameter("cy",(height_-1)/2.0);if(fx_<=0||fy_<=0)throw std::invalid_argument("Synthetic focal lengths must be positive");
    auto qos=rclcpp::SensorDataQoS();rgb_pub_=create_publisher<sensor_msgs::msg::Image>("/camera/color/image_raw",qos);depth_pub_=create_publisher<sensor_msgs::msg::Image>("/camera/depth/image_raw",qos);info_pub_=create_publisher<sensor_msgs::msg::CameraInfo>("/camera/camera_info",qos);gt_pub_=create_publisher<rgbd_perception_msgs::msg::Obstacle3DArray>("/ground_truth/obstacles",10);
    timer_=create_wall_timer(std::chrono::duration<double>(1.0/fps_),[this]{publish();});RCLCPP_INFO(get_logger(),"Deterministic synthetic scene '%s' seed=%d",scene_.c_str(),seed_);
  }
 private:
  std::vector<Box> boxes() const {if(scene_=="single_obstacle")return{{0,0,1.65,.45,.38,.45,{40,60,230}}};if(scene_=="partial_occlusion")return{{-.12,0,1.6,.42,.42,.5,{30,200,40}},{.12,.02,1.9,.38,.36,.55,{220,60,50}}};return{{-.55,.08,1.65,.35,.42,.5,{40,60,230}},{.05,-.18,1.9,.42,.35,.6,{30,200,40}},{.62,.12,2.15,.5,.48,.38,{220,60,50}}};}
  void publish(){auto stamp=now();cv::Mat rgb(height_,width_,CV_8UC3,cv::Scalar(90,90,90));cv::Mat depth(height_,width_,CV_16UC1,cv::Scalar(3000));const auto bs=boxes();std::mt19937 rng(seed_);std::normal_distribution<double>noise(0,scene_=="noisy_depth"?0.012:0.001);
    for(int v=0;v<height_;++v)for(int u=0;u<width_;++u){double dx=(u-cx_)/fx_,dy=(v-cy_)/fy_,best=3.0;cv::Vec3b color(100+v*50/height_,100+u*50/width_,100);for(const auto&b:bs){double zfront=b.z-b.sz/2;double x=dx*zfront,y=dy*zfront;if(std::abs(x-b.x)<=b.sx/2&&std::abs(y-b.y)<=b.sy/2&&zfront<best){best=zfront;color=b.color;}}double z=best+noise(rng);if(scene_=="noisy_depth"&&((u*17+v*31+seed_)%97==0)){depth.at<uint16_t>(v,u)=0;}else depth.at<uint16_t>(v,u)=static_cast<uint16_t>(std::clamp(z*1000.0,0.0,65535.0));rgb.at<cv::Vec3b>(v,u)=color;}
    std_msgs::msg::Header h;h.stamp=stamp;h.frame_id=frame_;rgb_pub_->publish(*cv_bridge::CvImage(h,"bgr8",rgb).toImageMsg());depth_pub_->publish(*cv_bridge::CvImage(h,"16UC1",depth).toImageMsg());sensor_msgs::msg::CameraInfo ci;ci.header=h;ci.width=width_;ci.height=height_;ci.k={fx_,0,cx_,0,fy_,cy_,0,0,1};ci.p={fx_,0,cx_,0,0,fy_,cy_,0,0,0,1,0};info_pub_->publish(ci);
    rgbd_perception_msgs::msg::Obstacle3DArray gt;gt.header=h;int id=0;for(const auto&b:bs){rgbd_perception_msgs::msg::Obstacle3D o;o.id=id++;o.centroid.x=b.x;o.centroid.y=b.y;o.centroid.z=b.z;o.size.x=b.sx;o.size.y=b.sy;o.size.z=b.sz;o.confidence=1;gt.obstacles.push_back(o);}gt_pub_->publish(gt);}
  int width_,height_,seed_;double fps_,fx_,fy_,cx_,cy_;std::string scene_,frame_;rclcpp::TimerBase::SharedPtr timer_;rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr rgb_pub_,depth_pub_;rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_pub_;rclcpp::Publisher<rgbd_perception_msgs::msg::Obstacle3DArray>::SharedPtr gt_pub_;
};
int main(int argc,char**argv){rclcpp::init(argc,argv);try{rclcpp::spin(std::make_shared<SyntheticPublisher>());}catch(const std::exception&e){fprintf(stderr,"synthetic_rgbd_publisher: %s\n",e.what());rclcpp::shutdown();return 1;}rclcpp::shutdown();return 0;}
