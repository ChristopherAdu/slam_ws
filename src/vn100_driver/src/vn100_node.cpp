#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <cstring>
#include <sstream>

class VN100Node : public rclcpp::Node
{
public:
    VN100Node() : Node("vn100_node")
    {
        // Declare parameters
        this->declare_parameter<std::string>("port", "/dev/ttyUSB0");
        this->declare_parameter<int>("baudrate", 115200);
        this->declare_parameter<std::string>("frame_id", "imu_link");
        this->declare_parameter<int>("rate", 40);

        // Get parameters
        port_ = this->get_parameter("port").as_string();
        baudrate_ = this->get_parameter("baudrate").as_int();
        frame_id_ = this->get_parameter("frame_id").as_string();
        int rate = this->get_parameter("rate").as_int();

        // Create publishers
        imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("imu/data", 10);
        mag_pub_ = this->create_publisher<sensor_msgs::msg::MagneticField>("imu/mag", 10);

        // Open serial port
        if (!openPort()) {
            RCLCPP_ERROR(this->get_logger(), "Failed to open port %s", port_.c_str());
            return;
        }

        // Configure VN-100 to output IMU data
        configureVN100();

        // Create timer for reading data
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(1000 / rate),
            std::bind(&VN100Node::readAndPublish, this));

        RCLCPP_INFO(this->get_logger(), "VN-100 node started on %s at %d baud", 
                    port_.c_str(), baudrate_);
    }

    ~VN100Node()
    {
        if (fd_ >= 0) {
            close(fd_);
        }
    }

private:
    bool openPort()
    {
        fd_ = open(port_.c_str(), O_RDWR | O_NOCTTY);
        if (fd_ < 0) {
            return false;
        }

        struct termios options;
        tcgetattr(fd_, &options);
        
        // Set baud rate
        speed_t baud;
        switch (baudrate_) {
            case 9600: baud = B9600; break;
            case 19200: baud = B19200; break;
            case 38400: baud = B38400; break;
            case 57600: baud = B57600; break;
            case 115200: baud = B115200; break;
            default: baud = B115200; break;
        }
        
        cfsetispeed(&options, baud);
        cfsetospeed(&options, baud);

        // 8N1
        options.c_cflag &= ~PARENB;
        options.c_cflag &= ~CSTOPB;
        options.c_cflag &= ~CSIZE;
        options.c_cflag |= CS8;
        
        // No flow control
        options.c_cflag &= ~CRTSCTS;
        
        // Enable receiver
        options.c_cflag |= CREAD | CLOCAL;
        
        // Raw input
        options.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
        options.c_iflag &= ~(IXON | IXOFF | IXANY);
        options.c_oflag &= ~OPOST;

        tcsetattr(fd_, TCSANOW, &options);
        tcflush(fd_, TCIOFLUSH);
        
        return true;
    }

    void configureVN100()
    {
        // Request quaternion, angular rates, and accelerations at configured rate
        std::string cmd = "$VNWRG,07,40*XX\r\n";  // 40 Hz output rate
        write(fd_, cmd.c_str(), cmd.length());
        usleep(100000);
        
        // Request IMU measurements
        cmd = "$VNWRG,75,2,16,01,0050*XX\r\n";  // Output Group 2, IMU data
        write(fd_, cmd.c_str(), cmd.length());
        usleep(100000);
    }

    void readAndPublish()
    {
        char buffer[512];
        int n = read(fd_, buffer, sizeof(buffer) - 1);
        
        if (n > 0) {
            buffer[n] = '\0';
            std::string data(buffer);
            
            // Parse VNYMR (Yaw, Pitch, Roll, Mag, Accel, Gyro) message
            if (data.find("$VNYMR") != std::string::npos) {
                parseVNYMR(data);
            }
            // Parse VNIMU message
            else if (data.find("$VNIMU") != std::string::npos) {
                parseVNIMU(data);
            }
        }
    }

    void parseVNYMR(const std::string& data)
    {
        // Example: $VNYMR,+045.123,+012.456,-003.789,+00.123,+00.456,+00.789,+00.012,+00.034,+09.810,+00.001,+00.002,+00.003*XX
        
        std::istringstream iss(data);
        std::string token;
        std::vector<std::string> tokens;
        
        while (std::getline(iss, token, ',')) {
            tokens.push_back(token);
        }
        
        if (tokens.size() < 13) return;
        
        try {
            auto imu_msg = sensor_msgs::msg::Imu();
            imu_msg.header.stamp = this->now();
            imu_msg.header.frame_id = frame_id_;
            
            // Angular velocity (gyro) - tokens 10, 11, 12
            imu_msg.angular_velocity.x = std::stod(tokens[10]);
            imu_msg.angular_velocity.y = std::stod(tokens[11]);
            imu_msg.angular_velocity.z = std::stod(tokens[12].substr(0, tokens[12].find('*')));
            
            // Linear acceleration - tokens 7, 8, 9
            imu_msg.linear_acceleration.x = std::stod(tokens[7]);
            imu_msg.linear_acceleration.y = std::stod(tokens[8]);
            imu_msg.linear_acceleration.z = std::stod(tokens[9]);
            
            // Orientation from YPR - tokens 1, 2, 3 (yaw, pitch, roll in degrees)
            double yaw = std::stod(tokens[1]) * M_PI / 180.0;
            double pitch = std::stod(tokens[2]) * M_PI / 180.0;
            double roll = std::stod(tokens[3]) * M_PI / 180.0;
            
            // Convert YPR to quaternion
            double cy = cos(yaw * 0.5);
            double sy = sin(yaw * 0.5);
            double cp = cos(pitch * 0.5);
            double sp = sin(pitch * 0.5);
            double cr = cos(roll * 0.5);
            double sr = sin(roll * 0.5);
            
            imu_msg.orientation.w = cr * cp * cy + sr * sp * sy;
            imu_msg.orientation.x = sr * cp * cy - cr * sp * sy;
            imu_msg.orientation.y = cr * sp * cy + sr * cp * sy;
            imu_msg.orientation.z = cr * cp * sy - sr * sp * cy;
            
            imu_pub_->publish(imu_msg);
            
            // Publish magnetometer data
            auto mag_msg = sensor_msgs::msg::MagneticField();
            mag_msg.header = imu_msg.header;
            mag_msg.magnetic_field.x = std::stod(tokens[4]);
            mag_msg.magnetic_field.y = std::stod(tokens[5]);
            mag_msg.magnetic_field.z = std::stod(tokens[6]);
            
            mag_pub_->publish(mag_msg);
            
        } catch (const std::exception& e) {
            RCLCPP_WARN(this->get_logger(), "Failed to parse VNYMR: %s", e.what());
        }
    }

    void parseVNIMU(const std::string& data)
    {
        // Simplified IMU parsing - implement based on your VN-100 configuration
        RCLCPP_DEBUG(this->get_logger(), "Received VNIMU data");
    }

    std::string port_;
    int baudrate_;
    std::string frame_id_;
    int fd_ = -1;
    
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr mag_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<VN100Node>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
