#include<iostream>
#include<fcntl.h>
#include<unistd.h>
#include <termios.h>  
#include <cstring>    
#include <cerrno>


using namespace std;


static const char* CMD_LEFT     = "D";   // 左转
static const char* CMD_RIGHT    = "A";   // 右转
static const char* CMD_STOP     = "P";   // 停止
static const char* CMD_FEED_ON  = "G";   // 开始供弹
static const char* CMD_FEED_OFF = "J";   // 停止供弹
static const char* CMD_FIRE_ON  = "F";   // 开始发射
static const char* CMD_FIRE_OFF = "H";   // 停止发射


class SimpleSerial {
public:
    bool openPort(const std::string& dev, int baud) {
        // ① 打开
        fd_ = ::open(dev.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd_ < 0) {
            std::cerr << "open: " << strerror(errno) << "\n";
            return false;
        }
        tcflush(fd_, TCIOFLUSH);

        // ② 配置（顺序：tcgetattr → cfmakeraw → 控制位 → 波特率 → VMIN/VTIME → tcsetattr）
        struct termios tio{};
        if (tcgetattr(fd_, &tio) != 0) { ::close(fd_); fd_ = -1; return false; }
        cfmakeraw(&tio);
        tio.c_cflag |= (CLOCAL | CREAD);
        tio.c_cflag &= ~CSIZE;
        tio.c_cflag |= CS8;
        tio.c_cflag &= ~PARENB;
        tio.c_cflag &= ~CSTOPB;
        tio.c_cflag &= ~CRTSCTS;
        cfsetispeed(&tio, toSpeed(baud));
        cfsetospeed(&tio, toSpeed(baud));
        tio.c_cc[VMIN]  = 0;
        tio.c_cc[VTIME] = 0;
        if (tcsetattr(fd_, TCSANOW, &tio) != 0) { ::close(fd_); fd_ = -1; return false; }

        // 可选：拉高 DTR/RTS
        // int bits = TIOCM_DTR | TIOCM_RTS;
        // ::ioctl(fd_, TIOCMBIS, &bits);
        return true;
    }

    bool writeLine(const std::string& line) {
        // ③ 写
        std::string s = line + "\r\n";
        ssize_t n = ::write(fd_, s.data(), s.size());
        tcdrain(fd_);
        return n == (ssize_t)s.size();
    }

    int readSome(char* buf, size_t len) {
        // ③ 读
        return (int)::read(fd_, buf, len);
    }

    void closePort() {
        // ④ 关闭
        if (fd_ >= 0) {
            tcdrain(fd_);
            ::close(fd_);
            fd_ = -1;
        }
    }

    ~SimpleSerial() { closePort(); }

    private:
        int fd_ = -1;
        static speed_t toSpeed(int baud) {
        switch (baud) {
            case 9600:   return B9600;
            case 115200: return B115200;
            default:     return B9600; // 默认给9600
        }
    }
};
int main(){
    SimpleSerial port1;

    if (!port1.openPort("/dev/ttyUSB0", 9600)) {
    std::cerr << "串口打开失败，程序退出！" << std::endl;
    return -1; // 打开失败直接退出，不执行后续动作
}
    // // 1. 发送 A (你的 CMD_RIGHT)
    // port1.writeLine(CMD_RIGHT);

    // // 2. 等待 1000ms
    // usleep(1000000);  // usleep在 <unistd.h> 里，单位是微秒，1000000 = 1秒

    // // 3. 发送 D (你的 CMD_LEFT)
    // port1.writeLine(CMD_LEFT);


//到达图片识别    
    port1.writeLine(CMD_RIGHT);
    usleep(800000);
    port1.writeLine(CMD_STOP);
    usleep(2000000);


//瞄准you边高分区
    port1.writeLine(CMD_LEFT);
    usleep(330000);
    port1.writeLine(CMD_STOP);
    usleep(2000000);
//FIRE
    port1.writeLine(CMD_FIRE_ON);
    port1.writeLine(CMD_FEED_ON);
    usleep(3000000);
    port1.writeLine(CMD_FIRE_OFF);
    port1.writeLine(CMD_FEED_OFF);
//复位
    port1.writeLine(CMD_LEFT);
    usleep(1230000);
    port1.writeLine(CMD_STOP);
    usleep(2000000);

    port1.writeLine(CMD_RIGHT);
    usleep(400000);
    port1.writeLine(CMD_STOP);
    usleep(1000000);

    port1.writeLine(CMD_RIGHT);
    usleep(1230000);
    port1.writeLine(CMD_STOP);
    usleep(5000000);


//瞄准左边高分区
    port1.writeLine(CMD_LEFT);
    usleep(1230000);
    port1.writeLine(CMD_STOP);
    usleep(2000000);

//FIRE
    port1.writeLine(CMD_FIRE_ON);
    port1.writeLine(CMD_FEED_ON);
    usleep(3000000);
    port1.writeLine(CMD_FIRE_OFF);
    port1.writeLine(CMD_FEED_OFF);

    // port1.writeLine(CMD_LEFT);
    // usleep(330000);
    // port1.writeLine(CMD_STOP);
    // usleep(2000000);

    // port1.writeLine(CMD_RIGHT);
    // usleep(1230000);
    // port1.writeLine(CMD_STOP);
    // usleep(1000000);

    // port1.writeLine(CMD_RIGHT);
    // usleep(330000);
    // port1.writeLine(CMD_STOP);
    // usleep(5000000);

    port1.closePort();

    return 0;
}