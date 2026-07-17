#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/core/persistence.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
struct Entry{double rgb_t,depth_t;std::string rgb,depth;};
class Offline:public rclcpp::Node{public:Offline():Node("offline_rgbd_publisher"){root_=declare_parameter("sequence_path",std::string("data/sample_sequence"));loop_=declare_parameter("loop",false);fps_=declare_parameter("fps",10.0);frame_=declare_parameter("frame_id",std::string("camera_link"));load();auto q=rclcpp::SensorDataQoS();rgb_=create_publisher<sensor_msgs::msg::Image>("/camera/color/image_raw",q);depth_=create_publisher<sensor_msgs::msg::Image>("/camera/depth/image_raw",q);info_=create_publisher<sensor_msgs::msg::CameraInfo>("/camera/camera_info",q);timer_=create_wall_timer(std::chrono::duration<double>(1/fps_),[this]{tick();});}
private:void load(){std::ifstream f(root_+"/associations.txt");if(!f)throw std::runtime_error("Missing associations.txt under "+root_);std::string l;while(std::getline(f,l)){if(l.empty()||l[0]=='#')continue;std::istringstream s(l);Entry e;if(s>>e.rgb_t>>e.rgb>>e.depth_t>>e.depth)entries_.push_back(e);}if(entries_.empty())throw std::runtime_error("No valid associations");cv::FileStorage y(root_+"/camera.yaml",cv::FileStorage::READ);if(!y.isOpened())throw std::runtime_error("Missing camera.yaml");y["fx"]>>fx_;y["fy"]>>fy_;y["cx"]>>cx_;y["cy"]>>cy_;}
void tick(){if(index_>=entries_.size()){if(loop_)index_=0;else{timer_->cancel();RCLCPP_INFO(get_logger(),"Offline sequence complete");return;}}const auto&e=entries_[index_++];auto color=cv::imread(root_+"/"+e.rgb,cv::IMREAD_COLOR),depth=cv::imread(root_+"/"+e.depth,cv::IMREAD_UNCHANGED);if(color.empty()||depth.empty()){RCLCPP_ERROR(get_logger(),"Cannot read pair %s %s",e.rgb.c_str(),e.depth.c_str());return;}std_msgs::msg::Header h;h.stamp=now();h.frame_id=frame_;rgb_->publish(*cv_bridge::CvImage(h,"bgr8",color).toImageMsg());std::string enc=depth.type()==CV_16UC1?"16UC1":"32FC1";depth_->publish(*cv_bridge::CvImage(h,enc,depth).toImageMsg());sensor_msgs::msg::CameraInfo i;i.header=h;i.width=color.cols;i.height=color.rows;i.k={fx_,0,cx_,0,fy_,cy_,0,0,1};info_->publish(i);}
std::string root_,frame_;bool loop_;double fps_,fx_{0},fy_{0},cx_{0},cy_{0};size_t index_{0};std::vector<Entry>entries_;rclcpp::TimerBase::SharedPtr timer_;rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr rgb_,depth_;rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_;};int main(int argc,char**argv){rclcpp::init(argc,argv);try{rclcpp::spin(std::make_shared<Offline>());}catch(const std::exception&e){fprintf(stderr,"offline_rgbd_publisher: %s\n",e.what());rclcpp::shutdown();return 1;}rclcpp::shutdown();return 0;}
