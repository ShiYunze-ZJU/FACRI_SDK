#include "DAMIAO/DAMIAO_socketcan.hpp"
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <utility>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <unistd.h>
#include <cstring>

namespace damiao
{
SocketCAN::~SocketCAN()
{
  if (this->isOpen())
    this->close();
}

void SocketCAN::log_throttled_error(const std::string& interface_name) const{
  static auto last_log_time = std::chrono::steady_clock::now();
  auto now = std::chrono::steady_clock::now();
  std::chrono::duration<double> elapsed = now - last_log_time;

  if (elapsed.count() >= 5.0) {
      std::cerr << "Unable to write: Socket " << interface_name << " not open" << std::endl;
      last_log_time = now;
  }
}


//在CanBus::CanBus(const std::string& bus_name, CanDataPtr data_ptr, int thread_priority)
// : bus_name_(bus_name), data_ptr_(data_ptr)中调用如下

// while (!socket_can_.open(bus_name, std::function<void(const can_frame& frame)> handler, thread_priority)
//&& ros::ok())
bool SocketCAN::open(const std::string& interface, std::function<void(const can_frame& frame)> handler,
                     int thread_priority)
{
  //在static void* socketcan_receiver_thread(void* argv)这个函数里
  //sock->reception_handler(rx_frame);
  reception_handler = std::move(handler);
  // Request a socket
  sock_fd_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);//socket() 函数返回一个 socketcan 的句柄，后续的操作都是基于这个句柄的。
  if (sock_fd_ == -1)
  {
    //ROS_ERROR("Error: Unable to create a CAN socket");
    std::cerr << "[ERROR] Error: Unable to create a CAN socket" << std::endl;
    return false;
  }
  else
  {
    std::cout << "[INFO] SocketCAN " << sock_fd_ << " created successfully" << std::endl;
  }
  /*int enable_canfd = 1;
  if (setsockopt(sock_fd_, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enable_canfd, sizeof(enable_canfd)) != 0)
  {
    std::cerr << "[ERROR] Failed to enable CAN FD support on socket" << std::endl;
    ::close(sock_fd_);
    sock_fd_ = -1;
    return false;
  }*/
  char name[16] = {};  // avoid stringop-truncation
  strncpy(name, interface.c_str(), interface.size());
  strncpy(interface_request_.ifr_name, name, IFNAMSIZ);
  // Get the index of the network interface
  if (ioctl(sock_fd_, SIOCGIFINDEX, &interface_request_) == -1)
  {
    //ROS_ERROR("Unable to select CAN interface %s: I/O control error", name);
    std::cerr << "[ERROR] Unable to select CAN interface " << name << ": I/O control error" << std::endl;
    // Invalidate unusable socket
    close();
    return false;
  }
  // Bind the socket to the network interface
  address_.can_family = AF_CAN;// 指定协议族
  address_.can_ifindex = interface_request_.ifr_ifindex; // 设备索引
  int rc = bind(sock_fd_, reinterpret_cast<struct sockaddr*>(&address_), sizeof(address_));
  if (rc == -1)
  {
    //ROS_ERROR("Failed to bind socket to %s network interface", name);
    std::cerr << "[ERROR] Failed to bind socket to " << name << " network interface" << std::endl;
    close();
    return false;
  }

  std::cout << "can0 create ok+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++\n";

  // Start a separate, event-driven thread for frame reception
  return startReceiverThread(thread_priority);
}

void SocketCAN::close()
{
  terminate_receiver_thread_ = true;
  while (receiver_thread_running_)
    ;

  if (!isOpen())
    return;
  // Close the file descriptor for our socket
  ::close(sock_fd_);
  sock_fd_ = -1;
}

bool SocketCAN::isOpen() const
{
  return (sock_fd_ != -1);
}

void SocketCAN::write(can_frame* frame) const
{
  if (!isOpen())
  {
    //ROS_ERROR_THROTTLE(5., "Unable to write: Socket %s not open", interface_request_.ifr_name);
    log_throttled_error(interface_request_.ifr_name);
    return;
  }
  if (::write(sock_fd_, frame, sizeof(can_frame)) == -1)
  {
    //ROS_DEBUG_THROTTLE(5., "Unable to write: The %s tx buffer may be full", interface_request_.ifr_name);
    std::cerr << "[ERROR] Unable to write: The " << interface_request_.ifr_name << " tx buffer may be full" << std::endl;
    perror("write");
    log_throttled_error(interface_request_.ifr_name);
  }

}
static void* socketcan_receiver_thread(void* argv)
{
  /*
   * The first and only argument to this function
   * is the pointer to the object, which started the thread.
   */
  auto* sock = (SocketCAN*)argv;
  // Holds the set of descriptors, that 'select' shall monitor
  fd_set descriptors;
  // Buffer to store incoming frame
  // 初始化接收CAN帧的缓冲区
  can_frame rx_frame{};// 使用CAN帧结构体的默认构造函数进行初始化

  // Run until termination signal received
  std::this_thread::sleep_for(std::chrono::milliseconds(1000));
  sock->receiver_thread_running_ = true;// 标记接收线程正在运行
  std::cout << "[INFO] Receiver thread started, sock_fd_: " << sock->sock_fd_ << std::endl;

  // 循环运行，直到接收到终止信号
  while (!sock->terminate_receiver_thread_)
  {
    // 检查socket是否有效
    if (sock->sock_fd_ < 0)
    {
      std::cerr << "[ERROR] Invalid socket file descriptor: " << sock->sock_fd_ << std::endl;
      break;
    }

    // 完全初始化timeout结构体
    struct timeval timeout;
    timeout.tv_sec = 1;
    timeout.tv_usec = 0;

    // Clear descriptor set
    FD_ZERO(&descriptors);
    // Add socket descriptor
    FD_SET(sock->sock_fd_, &descriptors);

    // Wait until timeout or activity on any descriptor
    int ret = select(sock->sock_fd_ + 1, &descriptors, nullptr, nullptr, &timeout);

    if (ret < 0)
    {
      // select() 出错
      std::cerr << "[ERROR] select() failed: " << strerror(errno) << " (errno: " << errno << ")" << std::endl;
      break;  // 退出线程
    }
    else if (ret == 0)
    {
      // 超时，这是正常的，继续循环    
      continue;
    }
    else
    {
      // socket有数据可读
      size_t len = read(sock->sock_fd_, &rx_frame, CAN_MTU);
      if (len < 0)
      {
        std::cerr << "[ERROR] read() failed: " << strerror(errno) << " (errno: " << errno << ")" << std::endl;
        break;  // 退出线程
      }
      else if (len == 0)
      {
        // socket被关闭
        std::cerr << "[WARNING] Socket closed by peer" << std::endl;
        break;
      }
      else
      {
        // 成功读取数据
        if (sock->reception_handler != nullptr)
        {
          sock->reception_handler(rx_frame);
        }
        else
        {
          std::cout << "[WARNING] No reception handler set" << std::endl;
        }
      }
    }
  }
  // 标记接收线程已停止运行
  sock->receiver_thread_running_ = false;
  std::cout << "[INFO] Receiver thread stopped" << std::endl;
  return nullptr;
}

bool SocketCAN::startReceiverThread(int thread_priority)
{
  // Frame reception is accomplished in a separate, event-driven thread.
  // See also: https://www.thegeekstuff.com/2012/04/create-threads-in-linux/
  // 标记为false，表示接收线程尚未被请求终止。  
  // 这个标志将在需要停止线程时被设置为true.
  terminate_receiver_thread_ = false;
  // 使用pthread_create函数创建一个新线程，该线程将执行socketcan_receiver_thread函数
   // receiver_thread_id_用于存储新创建的线程的标识符。
    // 第四个参数是传递给线程函数的参数，这里是当前SocketCAN类的实例指针（this）。  
  int rc = pthread_create(&receiver_thread_id_, nullptr, &socketcan_receiver_thread, this);
  if (rc != 0)
  {
    std::cout << "[ERROR] Unable to start receiver thread" << std::endl;
    return false;
  }
  //ROS_INFO("Successfully started receiver thread with ID %lu", receiver_thread_id_);
  std::cout << "[INFO] Successfully started receiver thread with ID " << receiver_thread_id_ << std::endl;
  std::cout << "[INFO] Attempting to set thread priority to " << thread_priority << std::endl;

  sched_param sched{ .sched_priority = thread_priority };
  // 使用pthread_setschedparam函数设置接收线程的调度策略和优先级。
  // 第一个参数是线程的标识符。
  // 第二个参数是调度策略，这里使用SCHED_FIFO（先进先出调度策略）。
  // 第三个参数是指向sched_param结构体的指针，包含具体的调度参数。
  // 注意：设置线程的调度策略和优先级可能需要相应的权限（如root权限）。

  // 尝试设置实时调度策略（需要root权限）
  int ret = pthread_setschedparam(receiver_thread_id_, SCHED_FIFO, &sched);

  if (ret != 0)
  {
    // 没有root权限，设置会失败，改用普通调度策略
    std::cout << "[WARNING] Failed to set real-time scheduling policy (SCHED_FIFO). " << std::endl;
    std::cout << "[WARNING] This is normal when running without root privileges. " << std::endl;
    std::cout << "[INFO] Fallback to SCHED_OTHER (default scheduler)." << std::endl;

    // 使用SCHED_OTHER策略（非实时调度），优先级参数会被忽略
    sched_param default_sched{ .sched_priority = 0 };
    pthread_setschedparam(receiver_thread_id_, SCHED_OTHER, &default_sched);
  }
  else
  {
    std::cout << "[INFO] Successfully set real-time scheduling policy (SCHED_FIFO)" << std::endl;
  }

  return true;
}

}  // namespace can
