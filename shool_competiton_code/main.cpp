/*
 * ============================================================================
 *  自动迫击炮全流程（4.2）—— 单文件工程 main.cpp
 * ============================================================================
 *
 *  串口指令（与已烧录的下位机一致，9600 8N1 + CRLF）：
 *      A  炮台匀速向左转（持续转，直到收到 P）
 *      D  炮台匀速向右转（持续转，直到收到 P）
 *      P  炮台停止
 *      G  开始供弹（PB14 高 / PB15 低 + TIM1 给速度）
 *      J  停止供弹
 *      F  摩擦轮满速 -> 开始发射
 *      H  摩擦轮停止 -> 结束发射
 *
 *  ---------------------------------------------------------------------------
 *  全自动流程（启动后无需任何按键）：
 *      ① 向右转 1 秒            -> D, 1000ms, P
 *      ② 识别 left / right      -> 识别成功那一帧存 result/detect_xxx.png
 *      ③ 按结果转向             -> left  : A, 1500ms, P
 *                                  right : A,  500ms, P
 *      ④ 供弹 + 发射            -> G 与 F 同时发，持续 20 秒
 *                                  20 秒后 J 停供弹、H 停摩擦轮
 *      ⑤ 发射后复位转           -> left  : A,  500ms, P
 *                                  right : A, 1500ms, P
 *      ⑥ 扫描二维码 + A* 规划   -> 结果图存 result/path_xxx.png
 *      ⑦ 向右转 1 秒            -> D, 1000ms, P
 *  ---------------------------------------------------------------------------
 *
 *  输出文件（都放在程序工作目录下的 result/ 里，目录不存在会自动创建）：
 *      result/detect_<时间戳>.png     识别出方向的完成帧（绿框 + 方向标注）
 *      result/path_<时间戳>.png       A* 最短路径结果图
 *
 *  编译：见 CMakeLists.txt（目标名 school_competition_code）
 *  运行：./start
 * ============================================================================
 */

#include <opencv2/opencv.hpp>
#include <opencv2/imgproc.hpp>
#ifdef HAVE_ZBAR
#include <zbar.h>
#endif

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <iostream>
#include <mutex>
#include <queue>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

/* ---- POSIX 相关 ---- */
#include <dirent.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <sys/select.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <termios.h>
#include <unistd.h>
#include <ctime>

using namespace cv;
using namespace std;

/* ============================ 串口封装 ============================ */
class SimpleSerial
{
public:
    SimpleSerial() {}
    ~SimpleSerial() { closePort(); }

    bool openPort(const string& dev, int baud = 9600, bool raiseDtr = true)
    {
        closePort();
        fd_ = ::open(dev.c_str(), O_RDWR | O_NOCTTY | O_NDELAY);
        if (fd_ < 0) return false;

        termios tio;
        memset(&tio, 0, sizeof(tio));
        if (tcgetattr(fd_, &tio) != 0) { closePort(); return false; }

        cfmakeraw(&tio);
        speed_t sp = toSpeed(baud);
        cfsetispeed(&tio, sp);
        cfsetospeed(&tio, sp);
        tio.c_cflag |= (CLOCAL | CREAD);
        tio.c_cflag &= ~CRTSCTS;
        tio.c_cc[VMIN]  = 0;
        tio.c_cc[VTIME] = 5;

        if (tcsetattr(fd_, TCSANOW, &tio) != 0) { closePort(); return false; }
        tcflush(fd_, TCIOFLUSH);

        if (raiseDtr)
        {
            int bits = TIOCM_DTR | TIOCM_RTS;
            ::ioctl(fd_, TIOCMBIS, &bits);
        }
        return true;
    }

    /* 发一行，自动补 \r\n */
    bool writeLine(const string& line)
    {
        if (fd_ < 0) return false;
        string s = line + "\r\n";
        ssize_t n = ::write(fd_, s.data(), s.size());
        tcdrain(fd_);
        return n == (ssize_t)s.size();
    }

    void closePort() { if (fd_ >= 0) { ::close(fd_); fd_ = -1; } }
    bool isOpen() const { return fd_ >= 0; }

private:
    int fd_ = -1;
    static speed_t toSpeed(int baud)
    {
        switch (baud)
        {
        case 9600:   return B9600;
        case 19200:  return B19200;
        case 38400:  return B38400;
        case 57600:  return B57600;
        case 115200: return B115200;
        default:     return B9600;
        }
    }
};

/* ============================ 可调参数 ============================ */
static const int    TARGET_FPS        = 30;      /* 识别帧率上限 */
static const int    SERIAL_BAUD       = 9600;    /* ★与串口助手一致，勿随意改 */
static const bool   SERIAL_RAISE_DTR  = true;

static const char*  CMD_LEFT     = "D";          /* 匀速左转（实测 D = 左） */
static const char*  CMD_RIGHT    = "A";          /* 匀速右转（实测 A = 右） */
static const char*  CMD_STOP     = "P";          /* 炮台停止 */
static const char*  CMD_FEED_ON  = "G";          /* 开始供弹 */
static const char*  CMD_FEED_OFF = "J";          /* 停止供弹 */
static const char*  CMD_FIRE_ON  = "F";          /* 摩擦轮满速 = 开始发射 */
static const char*  CMD_FIRE_OFF = "H";          /* 摩擦轮停止 = 结束发射 */

static const int    TURN_TO_RIGHT_MS   = 800;    /* ① 先向右转 0.8 秒 */
static const int    TURN_LEFT_LONG_MS  = 1233;   /* 识别为 left 时左转 1.233 秒 */
static const int    TURN_LEFT_SHORT_MS = 333;    /* 识别为 right 时左转 0.333 秒 */
static const int    TURN_AFTER_QR_MS   = 800;    /* ⑦ 扫完码向右转 0.8 秒 */

static const int    FIRE_DURATION_MS = 20000;    /* 供弹 + 发射同时持续 20 秒 */

static const int    RESULT_SHOW_MS    = 1200;    /* 结果图停留时间 */

/* 识别参数（阈值已按实际环境调好，勿随意改动） */
static const double MIN_PAPER_AREA    = 10000;
static const double COLOR_DIFF_THRESH = 60.0;
static const int    MIN_SHAPE_AREA    = 300;
static const int    FRAME_CONFIRM     = 2;
static const bool   SHAPE_DEBUG       = false;   /* true: 把拉正图/二值图存到 result/ 便于排查 */
static const bool   DIR_INVERT        = false;   /* 相机镜像 / 炮管装反时改 true */
static const bool   DIR_FINAL_INVERT  = true;    /* ★识别结束后 left/right 全部取反（含颜色规则之后） */

/* 曝光参数（只在二维码扫描阶段生效；图案识别阶段保持摄像头自动曝光）
   CAM_MANUAL_EXPOSURE  总开关：false = 什么都不动，交给摄像头自动曝光
   CAM_EXPOSURE_PERCENT 手动曝光时间 = 自动曝光当时值的百分之多少（越小画面越暗）
   CAM_EXPOSURE_MIN     手动曝光时间的下限，防止读到的自动值很小导致画面过暗
   CAM_EXPOSURE_FALLBACK 读不到自动曝光值时使用的固定值
   曝光时间单位是 0.1 毫秒：100 = 10 毫秒（约等于 1/100 秒），333 ≈ 一帧 30fps 的时间 */
static const bool   CAM_MANUAL_EXPOSURE   = true;
static const int    CAM_EXPOSURE_PERCENT  = 60;
static const int    CAM_EXPOSURE_MIN      = 40;
static const int    CAM_EXPOSURE_FALLBACK = 130;

/* ============================ 通用工具 ============================ */
static void sleepMs(int ms) { this_thread::sleep_for(chrono::milliseconds(ms)); }

static int64_t nowMs()
{
    return (int64_t)chrono::duration_cast<chrono::milliseconds>(
               chrono::steady_clock::now().time_since_epoch()).count();
}

static void ensureResultDir() { ::mkdir("result", 0777); }   /* 已存在则忽略 */

/* result 目录的绝对路径：日志里打印出来，免得存对了位置却找不到 */
static string resultDirAbs()
{
    char buf[4096];
    if (getcwd(buf, sizeof(buf))) return string(buf) + "/result";
    return "result";
}

static vector<string> g_savedFiles;               /* 本次运行存过的所有图 */
static string g_qrNote = "尚未进行";               /* 二维码阶段是怎么结束的，结束时打印 */

static string resultPath(const char* prefix)
{
    char ts[64];
    time_t t = time(nullptr);
    struct tm lt;
    localtime_r(&t, &lt);
    strftime(ts, sizeof(ts), "%Y%m%d_%H%M%S", &lt);

    char full[192];
    snprintf(full, sizeof(full), "result/%s_%s.png", prefix, ts);
    return string(full);
}

static void saveImage(const Mat& img, const char* prefix, const char* desc)
{
    if (img.empty()) { cout << "[存图] " << desc << " 为空，跳过" << endl; return; }
    string p = resultPath(prefix);
    if (imwrite(p, img))
    {
        g_savedFiles.push_back(p);
        cout << "[存图] " << desc << " -> " << resultDirAbs() << "/" << p.substr(7) << endl;
    }
    else                 cout << "[存图] 保存失败: " << p << endl;
}

/* 流程结束时（正常或提前退出都算）报告：存图目录在哪、这次到底存了哪些 */
static void printSaved(const char* why)
{
    cout << "   存图目录 : " << resultDirAbs() << endl;
    if (!g_qrNote.empty()) cout << "   " << g_qrNote << endl;
    if (why && *why) cout << "   说明     : " << why << endl;
    if (g_savedFiles.empty())
    {
        cout << "   本次存图 : 无" << endl;
    }
    else
    {
        cout << "   本次存图 : 共 " << g_savedFiles.size() << " 张" << endl;
        for (const auto& f : g_savedFiles) cout << "     - " << f << endl;
    }
}

/* ============================ 卡死看门狗 ============================ */
/* 程序"无响应"有两种可能：摄像头不再出画面（程序卡在等下一帧），或者某一步计算太慢。
   光看屏幕分不出来，所以让主循环随时登记"我现在做到哪一步"，
   另开一个线程盯着：超过 limitMs 没有任何登记，就在终端打印卡在哪一步、
   把最后一帧存进 result/，然后退出（退出码 9），避免窗口一直僵着。 */
static int64_t      g_progressMs = 0;      /* 最近一次登记的时刻 */
static const char*  g_stage = "启动";       /* 当前在做什么：只指向字符串常量，线程间读写安全 */
static Mat          g_guardImg;             /* 最后一帧（加锁保护），卡死时存它 */
static std::mutex   g_guardMtx;

/* 主循环每换一步就调用一次 */
static void touchProgress(const char* stage)
{
    g_stage = stage;
    g_progressMs = nowMs();
}

static void setGuardImg(const Mat& img)
{
    if (img.empty()) return;
    std::lock_guard<std::mutex> lk(g_guardMtx);
    g_guardImg = img.clone();
}

static void startWatchdog(int limitMs)
{
    touchProgress("启动");
    std::thread([limitMs]() {
        while (true)
        {
            sleepMs(300);
            const int64_t gap = nowMs() - g_progressMs;
            if (gap < limitMs) continue;

            const char* st = g_stage;               /* 快照一次，后面都用这个 */
            cerr << "\n[看门狗] 程序已经 " << (int)(gap / 1000) << " 秒没有进展，卡在：「"
                 << st << "」这一步\n";
            if (strcmp(st, "读帧") == 0)
            {
                cerr << "[看门狗] 原因：摄像头不再送出画面（虚拟机里的 USB 摄像头卡住了），"
                        "不是识别算法的问题。把摄像头重新连接一次再运行通常就好\n";
            }
            else
            {
                cerr << "[看门狗] 原因：这一步计算量过大，单次耗时超过 " << limitMs / 1000 << " 秒\n";
            }

            Mat last;
            {
                std::lock_guard<std::mutex> lk(g_guardMtx);
                if (!g_guardImg.empty()) last = g_guardImg.clone();
            }
            if (!last.empty())
            {
                const string p = resultPath("qr_stall");
                if (imwrite(p, last))
                    cerr << "[看门狗] 卡死前最后一帧已存到 " << resultDirAbs() << "/" << p.substr(7) << "\n";
            }
            printSaved("程序卡死，被看门狗终止（见上方 [看门狗] 行）");
            cout.flush();
            cerr.flush();
            ::_Exit(9);
        }
    }).detach();
}

/* ============================ 曝光 ============================ */
/* 让画面比自动曝光暗一些。
   做法：先读出自动曝光当时的曝光时间，再切成手动曝光，并把曝光时间缩短到它的
   CAM_EXPOSURE_PERCENT%。之所以"按比例缩"而不是写死一个值：不同光线、不同型号摄像头的
   自动曝光值差别很大，写死一个值在暗处会一片黑、在亮处又不够暗。
   必须在分辨率设置完之后再调：有些驱动在改分辨率时会把曝光重置回自动。
   tag：打印日志时用来区分是哪个阶段 */
static void applyExposure(VideoCapture& cap, const char* tag)
{
    if (!CAM_MANUAL_EXPOSURE) return;

    const double autoVal = cap.get(CAP_PROP_EXPOSURE);      /* 自动曝光下的当前值 */
    if (!cap.set(CAP_PROP_AUTO_EXPOSURE, 1))                 /* V4L2 后端：1 = 手动，3 = 自动 */
    {
        cout << "[信息] " << tag << "：摄像头不支持手动曝光，保持自动曝光" << endl;
        return;
    }

    int target;
    if (autoVal > 0)
        target = std::max(CAM_EXPOSURE_MIN, (int)(autoVal * CAM_EXPOSURE_PERCENT / 100.0));
    else
        target = CAM_EXPOSURE_FALLBACK;

    /* 刚从自动切到手动时，驱动要一点时间把模式落实，紧接着写曝光值常被拒绝（返回失败）。
       所以失败就等 100 毫秒再试，最多 5 次 */
    bool ok = false;
    for (int attempt = 1; attempt <= 5 && !ok; ++attempt)
    {
        ok = cap.set(CAP_PROP_EXPOSURE, target);
        if (!ok) sleepMs(100);
    }

    const double real = cap.get(CAP_PROP_EXPOSURE);         /* 读回来确认真的生效 */
    const double mode = cap.get(CAP_PROP_AUTO_EXPOSURE);    /* V4L2：1 = 手动，3 = 自动 */
    cout << "[信息] " << tag << "：曝光 自动时 " << autoVal
         << " -> 手动目标 " << target << "，实际生效 " << real
         << "，曝光模式读回 " << mode
         << "（单位 0.1 毫秒，数值越小画面越暗）" << endl;
    if (!ok)
    {
        cap.set(CAP_PROP_AUTO_EXPOSURE, 3);                 /* 设不进去就恢复自动，避免半手动状态 */
        cout << "[提示] " << tag << "：这台摄像头在虚拟机里不接受手动曝光值，已恢复自动曝光。"
             << "可以在终端执行  v4l2-ctl -d /dev/video0 --list-ctrls  把输出发给开发人员看" << endl;
    }
}

/* ============================ 摄像头 ============================ */
static VideoCapture openCamera()
{
    DIR* dir = opendir("/dev");
    if (dir)
    {
        bool found = false;
        struct dirent* ent;
        cout << "[信息] /dev 下的视频设备: ";
        while ((ent = readdir(dir)) != nullptr)
        {
            string name = ent->d_name;
            if (name.rfind("video", 0) == 0) { cout << "/dev/" << name << " "; found = true; }
        }
        cout << (found ? "" : "（未找到任何 video 设备！）") << endl;
        closedir(dir);
    }

    for (int idx = 0; idx < 10; ++idx)
    {
        VideoCapture cap(idx, CAP_V4L2);
        if (cap.isOpened())
        {
            cout << "[信息] 成功打开摄像头索引: " << idx << "（图案识别阶段：自动曝光，不调）" << endl;
            return cap;
        }
    }

    cerr << "[错误] 索引 0~9 都打不开摄像头，检查 ls /dev/video* 与权限" << endl;
    return VideoCapture();
}

/* 二维码扫描专用：按"从高到低"依次试几种分辨率，取摄像头真的能稳定出帧的最高一档。
   原因：2 米外的码只有约 100 像素宽，分辨率每高一档，码就多出几十个像素，直接决定能否解码。
   但请求的分辨率摄像头可能不支持（驱动会悄悄换成一档低的），所以必须：
     ① 读回实际分辨率，与请求的不一致就不算；
     ② 真的读 1 秒帧，一帧都出不来的也不算。
   后端顺序：先 V4L2（图案识别阶段用的就是它，虚拟机里最稳），再 CAP_ANY（自动协商）。
   gotFrames：带出预热 1 秒内读到的帧数 */
static VideoCapture openQrCamera(int& gotFrames)
{
    struct Res { int w, h; };
    static const Res resList[] = { {1920, 1080}, {1600, 1200}, {1280, 720} };
    static const int backends[] = { CAP_V4L2, CAP_ANY };

    for (int backend : backends)
    {
        for (const Res& r : resList)
        {
            for (int idx = 0; idx < 10; ++idx)
            {
                VideoCapture cap(idx, backend);
                if (!cap.isOpened()) continue;

                /* 720p 未压缩格式受 USB 带宽限制只有几 fps，先请求 MJPG */
                cap.set(CAP_PROP_FOURCC, VideoWriter::fourcc('M', 'J', 'P', 'G'));
                cap.set(CAP_PROP_FRAME_WIDTH,  r.w);
                cap.set(CAP_PROP_FRAME_HEIGHT, r.h);
                cap.set(CAP_PROP_AUTOFOCUS, 1);
                const int aw = (int)cap.get(CAP_PROP_FRAME_WIDTH);
                const int ah = (int)cap.get(CAP_PROP_FRAME_HEIGHT);
                const bool sizeOk = (aw == r.w && ah == r.h);

                int got = 0;
                if (sizeOk)
                {
                    Mat warm;
                    const int64_t tWarm = nowMs();
                    while (nowMs() - tWarm < 1000) { if (cap.read(warm) && !warm.empty()) ++got; }
                }

                cout << "[信息] 摄像头 " << (backend == CAP_V4L2 ? "V4L2" : "自动协商")
                     << " idx=" << idx << "  请求 " << r.w << "x" << r.h
                     << "  实际 " << aw << "x" << ah << "  预热 1 秒 " << got << " 帧"
                     << (sizeOk ? "" : "（摄像头不支持这一档）") << endl;
                if (sizeOk && got >= 3)
                {
                    gotFrames = got;
                    applyExposure(cap, "二维码阶段");      /* 分辨率定下来之后再调曝光 */
                    return cap;
                }
                cap.release();
                break;      /* 这个后端下只认第一台摄像头，换下一档分辨率 */
            }
        }
    }
    gotFrames = 0;
    return VideoCapture();
}

/* ============================ 图案识别 ============================ */
static double vertexAngle(const Point2f& prev, const Point2f& cur, const Point2f& next)
{
    Point2f v1 = prev - cur, v2 = next - cur;
    double l1 = norm(v1), l2 = norm(v2);
    if (l1 < 1e-6 || l2 < 1e-6) return 180.0;
    double cosA = v1.dot(v2) / (l1 * l2);
    cosA = max(-1.0, min(1.0, cosA));
    return acos(cosA) * 180.0 / CV_PI;
}

static int indexOfLargestAngle(const vector<Point>& contour)
{
    int n = (int)contour.size(), best = 0;
    double bestAngle = -1;
    for (int i = 0; i < n; ++i)
    {
        double a = vertexAngle(contour[(i - 1 + n) % n], contour[i], contour[(i + 1) % n]);
        if (a > bestAngle) { bestAngle = a; best = i; }
    }
    return best;
}

static Scalar meanColorOf(const Mat& bgr, const vector<Point>& contour)
{
    Mat mask = Mat::zeros(bgr.size(), CV_8UC1);
    fillPoly(mask, vector<vector<Point>>{contour}, Scalar(255));
    Mat eroded;
    erode(mask, eroded, getStructuringElement(MORPH_RECT, Size(5, 5)));
    return mean(bgr, (countNonZero(eroded) > 0) ? eroded : mask);
}

/* 0=三角形 1=四边形 2=圆形 -1=其他 */
static int classifyShape(const vector<Point>& approx, double area, double perimeter)
{
    double circularity = 4.0 * CV_PI * area / (perimeter * perimeter + 1e-6);
    if (circularity > 0.82 && (int)approx.size() >= 5) return 2;
    if ((int)approx.size() == 3) return 0;
    if ((int)approx.size() == 4 || (int)approx.size() == 5)
    {
        Rect r = boundingRect(approx);
        double fill = area / ((double)r.width * r.height + 1e-6);
        if (fill > 0.75) return 1;
    }
    return -1;
}

struct DetectedShapes
{
    bool valid = false;
    vector<Point> tri, sq, cir;
    Rect box;
};

/* 对一个黑底候选做"拉正 + 找三个图形"，三个都找到且聚拢才算成功 */
static bool tryBase(const Mat& work, const vector<Point>& baseContour, int baseThr,
                    double areaScale, double inv, int candIdx, DetectedShapes& out)
{
    static const Mat k3 = getStructuringElement(MORPH_RECT, Size(3, 3));

    /* 黑底是凸的方形；图形贴边会在轮廓上咬出缺口（如白三角贴着左边），
       所以先取凸包把缺口补回来，再拟合四个角 */
    vector<Point> hull;
    convexHull(baseContour, hull);
    vector<Point2f> quad;
    {
        const double peri = arcLength(hull, true);
        for (double eps : { 0.02, 0.03, 0.05 })
        {
            vector<Point> approx;
            approxPolyDP(hull, approx, eps * peri, true);
            if ((int)approx.size() == 4) { quad.assign(approx.begin(), approx.end()); break; }
        }
        if (quad.empty())
        {
            Point2f p4[4];
            minAreaRect(hull).points(p4);
            quad.assign(p4, p4 + 4);
        }
        Point2f cen(0, 0);
        for (const auto& p : quad) cen += p;
        cen *= 0.25f;
        sort(quad.begin(), quad.end(), [&cen](const Point2f& a, const Point2f& b) {
            return atan2(a.y - cen.y, a.x - cen.x) < atan2(b.y - cen.y, b.x - cen.x);
        });
    }
    auto sideLen = [](const Point2f& a, const Point2f& b) { return (float)norm(a - b); };
    const float baseSide = std::max({ sideLen(quad[0], quad[1]), sideLen(quad[1], quad[2]),
                                      sideLen(quad[2], quad[3]), sideLen(quad[3], quad[0]) });
    const int S = std::min(std::max((int)(baseSide * 3), 400), 700);   // 放大 3 倍，小图形也看得清
    const vector<Point2f> dstQuad = { { 0.f, 0.f }, { (float)S, 0.f },
                                     { (float)S, (float)S }, { 0.f, (float)S } };
    const Mat H = getPerspectiveTransform(quad, dstQuad);

    Mat rectV;
    warpPerspective(work, rectV, H, Size(S, S), INTER_CUBIC);
    /* 最外一圈清黑：贴边的图形不会和黑底外的白纸连成一片 */
    const int ring = std::max(2, S / 50);
    rectV(Rect(0, 0, S, ring)).setTo(0);
    rectV(Rect(0, S - ring, S, ring)).setTo(0);
    rectV(Rect(0, 0, ring, S)).setTo(0);
    rectV(Rect(S - ring, 0, ring, S)).setTo(0);

    /* 亮阈值跟着实际命中的黑底阈值走（baseThr + 30） */
    const int brightThr = std::min(baseThr + 30, 160);
    Mat bright;
    threshold(rectV, bright, brightThr, 255, THRESH_BINARY);
    morphologyEx(bright, bright, MORPH_OPEN, k3);
    vector<vector<Point>> contours;
    findContours(bright, contours, RETR_EXTERNAL, CHAIN_APPROX_SIMPLE);

    if (SHAPE_DEBUG)
    {
        ensureResultDir();
        char name[64];
        snprintf(name, sizeof(name), "result/debug_rect_%d.png", candIdx);
        imwrite(name, rectV);
        snprintf(name, sizeof(name), "result/debug_bin_%d.png", candIdx);
        imwrite(name, bright);
    }

    /* 面积门槛：按拉正放大比折算到拉正坐标系 */
    const double minShapeRect =
        100.0 * areaScale * (double)S * S / (contourArea(hull) + 1e-6);

    double triArea = 0, sqArea = 0, cirArea = 0;
    vector<Point> triR, sqR, cirR;
    for (const auto& c : contours)
    {
        const double area = contourArea(c);
        if (area < minShapeRect) continue;

        const double peri = arcLength(c, true);
        vector<Point> approx;
        approxPolyDP(c, approx, 0.02 * peri, true);

        const int shape = classifyShape(approx, area, peri);
        if (shape == 0 && area > triArea) { triArea = area; triR = c; }
        if (shape == 1 && area > sqArea)  { sqArea  = area; sqR  = c; }
        if (shape == 2 && area > cirArea) { cirArea = area; cirR = c; }
    }
    if (triR.empty() || sqR.empty() || cirR.empty()) return false;

    /* 三图形聚拢检查：都印在同一块黑底上，中心距不应超过图形尺寸的 3 倍 */
    {
        const Rect bt = boundingRect(triR), bs = boundingRect(sqR), bc = boundingRect(cirR);
        const double maxDim = std::max({ bt.width, bt.height, bs.width, bs.height,
                                         bc.width, bc.height });
        const Point2f ct(bt.x + bt.width / 2.0f, bt.y + bt.height / 2.0f);
        const Point2f cs(bs.x + bs.width / 2.0f, bs.y + bs.height / 2.0f);
        const Point2f cc(bc.x + bc.width / 2.0f, bc.y + bc.height / 2.0f);
        const double maxDist = std::max({ norm(ct - cs), norm(ct - cc), norm(cs - cc) });
        if (maxDist > 3.0 * std::max(maxDim, 1.0)) return false;
    }

    /* 轮廓映射回原帧坐标 */
    const Mat Hinv = H.inv();
    auto mapBack = [&Hinv, inv](const vector<Point>& c) -> vector<Point> {
        vector<Point2f> src, warped;
        src.reserve(c.size());
        for (const auto& p : c) src.emplace_back((float)p.x, (float)p.y);
        perspectiveTransform(src, warped, Hinv);
        vector<Point> res;
        res.reserve(warped.size());
        for (const auto& p : warped)
            res.emplace_back(cvRound(p.x * inv), cvRound(p.y * inv));
        return res;
    };
    out.tri = mapBack(triR);
    out.sq  = mapBack(sqR);
    out.cir = mapBack(cirR);
    out.valid = true;
    out.box = boundingRect(out.tri) | boundingRect(out.sq) | boundingRect(out.cir);
    return true;
}

/* 像二维码一样：先锁定黑底 -> 透视拉正成标准方块 -> 在拉正图里找三个图形
   -> 轮廓映射回原帧（方向几何 / 取色 / 标注都在原帧上做）。
   画面里可能有别的黑东西（黑衣服、黑沙发），所以不赌"最大那块"，
   而是把暗色块按面积从大到小逐个试：谁能找出三角 + 圆 + 方，谁就是黑底 */
static DetectedShapes detectShapes(const Mat& frame)
{
    DetectedShapes out;

    /* V = max(B,G,R)，拆通道 + 两次 cv::max，比整帧 BGR2HSV 快数倍 */
    Mat ch[3];
    split(frame, ch);
    Mat v;
    cv::max(ch[0], ch[1], v);
    cv::max(v, ch[2], v);
    GaussianBlur(v, v, Size(5, 5), 0);

    /* 宽于 640 的帧等比缩小后再算（提速 + 抗噪），轮廓最后放大回原帧 */
    const double s = (frame.cols > 640) ? 640.0 / frame.cols : 1.0;
    Mat work = v;
    if (s < 1.0) resize(v, work, Size(), s, s, INTER_AREA);
    const double areaScale = s * s;
    const double inv = 1.0 / s;
    const double frameArea = (double)work.rows * work.cols;
    static const Mat k3 = getStructuringElement(MORPH_RECT, Size(3, 3));

    /* 暗阈值从 70 起逐档放宽到 110：黑底打印偏灰 / 光线偏暗都能抓到 */
    for (int thr : { 70, 90, 110 })
    {
        Mat dark;
        threshold(work, dark, thr, 255, THRESH_BINARY_INV);
        morphologyEx(dark, dark, MORPH_OPEN, k3);
        vector<vector<Point>> cs;
        findContours(dark, cs, RETR_EXTERNAL, CHAIN_APPROX_SIMPLE);

        /* 收集候选并按面积从大到小排序，最多试 4 个 */
        vector<pair<double, size_t>> order;
        for (size_t i = 0; i < cs.size(); ++i)
        {
            const double a = contourArea(cs[i]);
            if (a < 0.001 * frameArea || a > 0.6 * frameArea) continue;
            const Rect r = boundingRect(cs[i]);
            const double ar = (double)r.width / (double)std::max(r.height, 1);
            if (ar < 0.3 || ar > 3.3) continue;               // 只排除极细长的条
            order.emplace_back(a, i);
        }
        sort(order.begin(), order.end(),
             [](const pair<double, size_t>& a, const pair<double, size_t>& b) {
                 return a.first > b.first;
             });

        const size_t nTry = std::min<size_t>(order.size(), 4);
        for (size_t k = 0; k < nTry; ++k)
        {
            DetectedShapes trial;
            if (tryBase(work, cs[order[k].second], thr, areaScale, inv, (int)k, trial))
                return trial;
        }
    }
    return out;
}

/* 判定：圆形 vs 正方形颜色；返回 left / right，并在图上标注 */
static string judge(Mat& frame, const DetectedShapes& s)
{
    Scalar cirColor = meanColorOf(frame, s.cir);
    Scalar sqColor  = meanColorOf(frame, s.sq);
    double colorDiff = norm(cirColor - sqColor);
    bool sameColor = (colorDiff < COLOR_DIFF_THRESH);

    int maxIdx = indexOfLargestAngle(s.tri);
    Point2f maxVertex(s.tri[maxIdx]);
    Moments m = moments(s.tri);
    Point2f centroid((float)(m.m10 / m.m00), (float)(m.m01 / m.m00));

    string direction = (maxVertex.x > centroid.x) ? "right" : "left";
    if (DIR_INVERT) direction = (direction == "right") ? "left" : "right";
    if (!sameColor) direction = (direction == "right") ? "left" : "right";

    /* ★最终结果全部取反：几何判定 + 颜色规则都算完之后，left <-> right 整体翻转 */
    if (DIR_FINAL_INVERT)
    {
        const string raw = direction;
        direction = (direction == "right") ? "left" : "right";
        cout << "[取反] " << raw << " -> " << direction << endl;
    }

    cout << "[判定] 圆形BGR=(" << cirColor[2] << "," << cirColor[1] << "," << cirColor[0]
         << ") 正方形BGR=(" << sqColor[2] << "," << sqColor[1] << "," << sqColor[0]
         << ") 色差=" << colorDiff
         << " 颜色" << (sameColor ? "相同" : "不同")
         << " | 最大角指向: " << direction << endl;

    /* 标注：绿框 + 红点 + 方向线 */
    rectangle(frame, s.box, Scalar(0, 255, 0), 3);
    circle(frame, maxVertex, 8, Scalar(0, 0, 255), -1);
    line(frame, centroid, maxVertex, Scalar(0, 0, 255), 2);
    putText(frame, direction, centroid + Point2f(-40, -40),
            FONT_HERSHEY_SIMPLEX, 1.2, Scalar(0, 0, 255), 3);
    putText(frame, sameColor ? "SAME COLOR" : "DIFF COLOR",
            Point(12, 34), FONT_HERSHEY_SIMPLEX, 0.8, Scalar(0, 255, 255), 2);
    return direction;
}

/* 识别阶段：连续命中 FRAME_CONFIRM 帧判定成功；成功帧存图 */
static bool detectDirection(VideoCapture& cap, string& directionOut, Mat& annotatedOut)
{
    const int64_t t0 = nowMs();
    const double frameIntervalMs = 1000.0 / TARGET_FPS;
    int64_t lastFrame = 0;
    int hitCount = 0;
    Mat lastImg;

    /* 不设超时：没识别到就一直识别（ESC 手动退出） */
    while (true)
    {
        if (nowMs() - lastFrame < frameIntervalMs) { sleepMs(2); continue; }

        Mat frame;
        if (!cap.read(frame) || frame.empty()) { sleepMs(5); continue; }
        lastFrame = nowMs();
        lastImg = frame;                                  // 只拷头，留作失败时的现场

        DetectedShapes cur = detectShapes(frame);
        if (cur.valid) ++hitCount; else hitCount = 0;

        if (cur.valid && hitCount >= FRAME_CONFIRM)
        {
            directionOut = judge(frame, cur);
            annotatedOut = frame.clone();
            saveImage(annotatedOut, "detect", "识别完成帧");
            destroyWindow("Mortar - Detect");
            return true;
        }

        /* 实时预览 */
        char info[128];
        snprintf(info, sizeof(info), "DETECTING  hit:%d  %.1fs",
                 hitCount, (nowMs() - t0) / 1000.0);
        putText(frame, info, Point(12, 34), FONT_HERSHEY_SIMPLEX, 0.75,
                Scalar(0, 255, 255), 2);
        if (cur.valid) rectangle(frame, cur.box, Scalar(0, 255, 0), 3);
        imshow("Mortar - Detect", frame);
        if (waitKey(1) == 27) break;
    }
    /* 没识别出来就退出（ESC）：把最后一帧存下来，方便事后看当时画面 */
    saveImage(lastImg, "detect_fail", "图案识别未完成时的最后一帧");
    return false;
}

/* ============================ 二维码解码 ============================ */
/* OpenCV 自带解码器是否参与。
   本机 OpenCV 没有链接 QUIRC（运行日志会出现 "Library QUIRC is not linked"），
   OpenCV 解码永远返回空，却每次都要跑完整检测，一次白耗几十到几百毫秒。
     有 zbar   ：默认 false —— 完全跳过 OpenCV 解码，全程 zbar（本机情况）
     没有 zbar ：强制 true  —— 只能靠 OpenCV */
#ifndef HAVE_ZBAR
static const bool USE_OPENCV_DECODER = true;
#else
static const bool USE_OPENCV_DECODER = false;
#endif

static string tryDecode(const Mat& img, QRCodeDetector& qr)
{
    if (img.empty()) return "";
    if (!USE_OPENCV_DECODER) return "";     // OpenCV 解码不可用：直接跳过，不浪费时间
    // detectAndDecodeCurved 对透视畸变/倾斜二维码更强（OpenCV >= 4.5.2）
#if (CV_VERSION_MAJOR > 4) || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR > 5) \
    || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR == 5 && CV_VERSION_PATCH >= 2)
    {
        Mat points, straight;
        string data = qr.detectAndDecodeCurved(img, points, straight);
        if (!data.empty() && data.find(':') != string::npos &&
            isdigit((unsigned char)data[0]))
            return data;
    }
#endif
    string data = qr.detectAndDecode(img);
    // 只有包含冒号且以数字开头的串才认为是有效地图信息
    if (!data.empty() && data.find(':') != string::npos &&
        isdigit((unsigned char)data[0]))
        return data;
    return "";
}

static Mat unsharp(const Mat& gray)
{
    Mat blur, out;
    GaussianBlur(gray, blur, Size(0, 0), 2.0);
    addWeighted(gray, 1.6, blur, -0.6, 0, out);
    return out;
}

static double sharpnessOf(const Mat& gray)
{
    Mat lap, abs16;
    Laplacian(gray, lap, CV_16S, 3);
    convertScaleAbs(lap, abs16);
    return mean(abs16)[0];
}

#ifdef HAVE_ZBAR
// zbar 解码（比 OpenCV 鲁棒得多）：输入需为 8 位灰度连续内存
static string zbarDecode(const Mat& gray)
{
    if (gray.empty()) return "";
    /* 一次解码内部会连续调用 zbar 很多次。每次调用都：① 处理一下窗口事件
       （让窗口不僵住、能响应系统）；② 登记一次"有进展"（不让看门狗误判） */
    pollKey();
    g_progressMs = nowMs();
    Mat wrapped;
    if (gray.isContinuous()) wrapped = gray;
    else gray.copyTo(wrapped);

    /* 扫描器只创建一次，并且只开二维码：关掉条形码等其它码制，每次扫描快数倍 */
    static zbar::ImageScanner scanner;
    static bool scannerReady = false;
    if (!scannerReady)
    {
        scanner.set_config(zbar::ZBAR_NONE,    zbar::ZBAR_CFG_ENABLE, 0);   // 先全部关闭
        scanner.set_config(zbar::ZBAR_QRCODE, zbar::ZBAR_CFG_ENABLE, 1);   // 只开二维码
        scannerReady = true;
    }

    zbar::Image imgZ(wrapped.cols, wrapped.rows, "Y800",
                     (uchar*)wrapped.data, wrapped.cols * wrapped.rows);
    scanner.scan(imgZ);
    for (zbar::Image::SymbolIterator it = imgZ.symbol_begin();
         it != imgZ.symbol_end(); ++it)
    {
        string d = it->get_data();
        if (!d.empty() && d.find(':') != string::npos &&
            isdigit((unsigned char)d[0]))
            return d;
    }
    return "";
}
#endif

/* 画线用：OpenCV 的 polylines 只接受整数点（CV_32S），
   传带小数的 Point2f 会触发断言 "p.checkVector(2, CV_32S) >= 0" 直接崩溃。
   解码仍然用带小数的角点，只有画框时才转成整数 */
static vector<Point> toDrawPts(const vector<Point2f>& pts)
{
    vector<Point> out;
    out.reserve(pts.size());
    for (const auto& p : pts) out.emplace_back(cvRound(p.x), cvRound(p.y));
    return out;
}

static void orderQuad(const vector<Point2f>& pts, vector<Point2f>& quad)
{
    Point2f cen(0, 0);
    for (const auto& p : pts) cen += p;
    cen.x /= 4; cen.y /= 4;
    quad.clear();
    for (const auto& p : pts) quad.push_back(p);
    sort(quad.begin(), quad.end(), [&](const Point2f& a, const Point2f& b) {
        return atan2(a.y - cen.y, a.x - cen.x) < atan2(b.y - cen.y, b.x - cen.x);
    });
}

/* 码的四条边平均长度（像素） */
static float quadSide(const vector<Point2f>& quad)
{
    auto d = [](const Point2f& a, const Point2f& b) { return (float)norm(a - b); };
    return (d(quad[0], quad[1]) + d(quad[1], quad[2]) +
            d(quad[2], quad[3]) + d(quad[3], quad[0])) * 0.25f;
}

/* 把 4 个角点围住的码透视拉正成边长 L 的正方形，四周留一圈静区（白边） */
static Mat warpQuadTo(const Mat& gray, const vector<Point2f>& quad, int L)
{
    const float quiet = std::max(8.0f, L * 0.1f);
    const int S = cvRound(L + quiet * 2);
    const Point2f dst[4] = { {quiet, quiet}, {quiet + L, quiet},
                             {quiet + L, quiet + L}, {quiet, quiet + L} };
    const Mat H = getPerspectiveTransform(quad.data(), dst);
    Mat flat;
    warpPerspective(gray, flat, H, Size(S, S), INTER_CUBIC);
    return flat;
}

// 透视矫正图上的渐进式解码：多尺寸 × 多变体，按性价比排序，命中即停
static string decodeRectified(const Mat& flat, QRCodeDetector& qr)
{
    string data;
    // 尺寸序列覆盖不同模块密度（QR 版本 4~12 大致对应 300~1100px）
    for (int size : {640, 460, 880, 320, 1100})
    {
        Mat img;
        resize(flat, img, Size(size, size), 0, 0, INTER_CUBIC);
#ifdef HAVE_ZBAR
        if (!USE_OPENCV_DECODER)
        {
            /* 本机路径：zbar 优先，原图 → Otsu 二值 → 锐化 → 自适应二值，命中即停 */
            if ((data = zbarDecode(img)).size()) return data;
            Mat bw;
            threshold(img, bw, 0, 255, THRESH_BINARY | THRESH_OTSU);
            if ((data = zbarDecode(bw)).size()) return data;
            if ((data = zbarDecode(unsharp(img))).size()) return data;
            adaptiveThreshold(img, bw, 255, ADAPTIVE_THRESH_GAUSSIAN_C,
                              THRESH_BINARY, 41, 10);
            if ((data = zbarDecode(bw)).size()) return data;
            continue;                        // 这个尺寸解不出，换下一个尺寸
        }
#endif
        if ((data = tryDecode(img, qr)).size()) return data;
        if ((data = tryDecode(unsharp(img), qr)).size()) return data;
        Mat bw;
        threshold(img, bw, 0, 255, THRESH_BINARY | THRESH_OTSU);
        if ((data = tryDecode(bw, qr)).size()) return data;
        adaptiveThreshold(img, bw, 255, ADAPTIVE_THRESH_GAUSSIAN_C,
                          THRESH_BINARY, 41, 10);
        if ((data = tryDecode(bw, qr)).size()) return data;
#ifdef HAVE_ZBAR
        if ((data = zbarDecode(img)).size()) return data;
        if ((data = zbarDecode(bw)).size()) return data;
#endif
    }
    return "";
}

// 用检测到的 4 角点把二维码透视拉正后解码——检测成功时性价比最高的一步
static string decodeViaQuad(const Mat& gray, const vector<Point2f>& pts,
                            QRCodeDetector& qr)
{
    vector<Point2f> quad;
    orderQuad(pts, quad);
    const int S = min(max((int)(quadSide(quad) * 6) + 64, 300), 1600);   // 放大 + 静区
    const Point2f dst[4] = { {24,24}, {(float)S-24,24}, {(float)S-24,(float)S-24}, {24,(float)S-24} };
    Mat H = getPerspectiveTransform(quad.data(), dst);
    Mat flat;
    warpPerspective(gray, flat, H, Size(S, S), INTER_CUBIC);
    return decodeRectified(flat, qr);
}

#ifdef HAVE_ZBAR
/* 已知 4 个角点时的 zbar 解码（USE_OPENCV_DECODER=false 时走这里）。
   只处理码本身那一小块：把码拉正后按原边长的 3~8 倍放大（覆盖不同模块数的码），
   每个尺寸下依次试 原图 → 锐化 → Otsu 二值 → 自适应二值，命中即停。
   以前是整帧放大 2 倍再扫 2560x1440 的大图：对小码没有增加任何信息，
   却每次白耗一两百毫秒，把帧率拖到 3 fps。 */
static string decodeCropZbar(const Mat& gray, const vector<Point2f>& quad)
{
    const float side = quadSide(quad);
    if (side < 8) return "";
    string data;
    for (double k : { 4.0, 6.0, 3.0, 8.0 })
    {
        const Mat flat = warpQuadTo(gray, quad, cvRound(side * k));
        const int L = cvRound(side * k);
        const int blk = std::max(3, (L / 20) | 1);      // 自适应二值的窗口约 2 个模块宽，必须为奇数
        for (int variant = 0; variant < 4; ++variant)
        {
            Mat img;
            switch (variant)
            {
                case 0: img = flat; break;
                case 1: img = unsharp(flat); break;
                case 2: threshold(flat, img, 0, 255, THRESH_BINARY | THRESH_OTSU); break;
                default:
                    adaptiveThreshold(flat, img, 255, ADAPTIVE_THRESH_GAUSSIAN_C,
                                      THRESH_BINARY, blk, 5);
            }
            if ((data = zbarDecode(img)).size()) return data;
        }
    }
    /* 拉正一直失败：角点可能不够准，换"不拉正、只把码周围裁出来放大"再试 */
    {
        Rect b = boundingRect(quad);
        const int pad = std::max(b.width, b.height) / 2;
        const Rect roi = Rect(b.x - pad, b.y - pad, b.width + pad * 2, b.height + pad * 2)
                         & Rect(0, 0, gray.cols, gray.rows);
        Mat up;
        resize(gray(roi), up, Size(), 4, 4, INTER_CUBIC);
        if ((data = zbarDecode(up)).size()) return data;
        if ((data = zbarDecode(unsharp(up))).size()) return data;
        Mat bw;
        threshold(up, bw, 0, 255, THRESH_BINARY | THRESH_OTSU);
        if ((data = zbarDecode(bw)).size()) return data;
    }
    return "";
}
#endif

// 智能解码一帧灰度图：快路径 → 透视矫正 → ROI 放大 → zbar → 全图兜底
// ptsKnown：调用方已经检测到的 4 个角点（有就传入，省掉一次整帧检测；带小数，拉正更准）
static string decodeFrameSmart(const Mat& gray, QRCodeDetector& qr,
                               const vector<Point2f>* ptsKnown = nullptr)
{
    string data;

#ifdef HAVE_ZBAR
    /* ===== 本机快速路径（OpenCV 无 QUIRC 时全程 zbar）=====
       0) 原图直解，最便宜；  1) 有角点就只裁码那一块拉正放大后解；
       2) 没有角点时才做全图放大兜底。前面的步骤已经跑过完整检测，
       这里不再做任何注定失败的 OpenCV 解码。 */
    if (!USE_OPENCV_DECODER)
    {
        if ((data = zbarDecode(gray)).size()) return data;

        vector<Point2f> pts;
        bool hasPts = (ptsKnown && ptsKnown->size() == 4);
        if (hasPts) pts = *ptsKnown;
        else hasPts = qr.detect(gray, pts) && pts.size() == 4;
        if (hasPts)
        {
            vector<Point2f> quad;
            orderQuad(pts, quad);
            if ((data = decodeCropZbar(gray, quad)).size()) return data;
            return "";                 // 框住了却解不出：全图放大帮不上忙，不再白耗时间
        }

        Mat up, bw;
        /* 全图放大兜底远处小码；1080p 输入时限制放大倍数，图太大会很慢 */
        const double k = std::min(2.0, 2560.0 / std::max(gray.cols, 1));
        resize(gray, up, Size(), k, k, INTER_CUBIC);
        if ((data = zbarDecode(up)).size()) return data;
        threshold(up, bw, 0, 255, THRESH_BINARY | THRESH_OTSU);
        if ((data = zbarDecode(bw)).size()) return data;
        if ((data = zbarDecode(unsharp(up))).size()) return data;
        return "";
    }
#endif

    // 0) 零成本快路径：清晰、近距时直接命中
    if ((data = tryDecode(gray, qr)).size()) return data;
    if ((data = tryDecode(unsharp(gray), qr)).size()) return data;

    vector<Point2f> pts;
    bool detected = (qr.detect(gray, pts) && pts.size() == 4);
    if (detected)
    {
        // ① 透视矫正解码（角点已知时，这一步胜过任何盲目放大）
        if ((data = decodeViaQuad(gray, pts, qr)).size()) return data;

        // ② ROI 裁剪放大（矫正失败的备胎：光照极端不均时仍有价值）
        float minx = 1e9f, miny = 1e9f, maxx = -1e9f, maxy = -1e9f;
        for (const auto& p : pts) {
            minx = min(minx, (float)p.x); miny = min(miny, (float)p.y);
            maxx = max(maxx, (float)p.x); maxy = max(maxy, (float)p.y);
        }
        int pad = (int)std::max(maxx - minx, maxy - miny);
        int x0 = max(0, (int)minx - pad), y0 = max(0, (int)miny - pad);
        int x1 = min(gray.cols, (int)maxx + pad), y1 = min(gray.rows, (int)maxy + pad);
        Mat crop = gray(Rect(x0, y0, x1 - x0, y1 - y0)).clone();
        for (int size : {500, 800})
        {
            Mat c2;
            resize(crop, c2, Size(size, size), 0, 0, INTER_CUBIC);
            if ((data = tryDecode(c2, qr)).size()) return data;
            if ((data = tryDecode(unsharp(c2), qr)).size()) return data;
            Mat bw;
            threshold(c2, bw, 0, 255, THRESH_BINARY | THRESH_OTSU);
            if ((data = tryDecode(bw, qr)).size()) return data;
        }
    }

    // ③ zbar 全图兜底（原图 + 2x 放大）
#ifdef HAVE_ZBAR
    if ((data = zbarDecode(gray)).size()) return data;
    {
        Mat up;
        resize(gray, up, Size(), 2, 2, INTER_CUBIC);
        if ((data = zbarDecode(up)).size()) return data;
    }
#endif

    // ④ 全图多尺度兜底（轻度，只试性价比最高的两档）
    for (double scale : {2.0, 3.0})
    {
        Mat up;
        resize(gray, up, Size(), scale, scale, INTER_CUBIC);
        GaussianBlur(up, up, Size(3, 3), 0);
        if ((data = tryDecode(up, qr)).size()) return data;
        Mat bw;
        threshold(up, bw, 0, 255, THRESH_BINARY | THRESH_OTSU);
        if ((data = tryDecode(bw, qr)).size()) return data;
    }
    return "";
}

// 兼容旧接口（图片文件 / 调试模式）：智能解码 + 离线重火力兜底
static string decodeQRCodeMultiScale(Mat src)
{
    QRCodeDetector qr;
    Mat gray;
    cvtColor(src, gray, COLOR_BGR2GRAY);

    string data = decodeFrameSmart(gray, qr);
    if (data.size()) return data;

    // 离线场景时间不限：补上 CLAHE 与完整多尺度
    Mat g;
    Ptr<CLAHE> clahe = createCLAHE(2.0, Size(8, 8));
    clahe->apply(gray, g);
    if ((data = tryDecode(g, qr)).size()) return data;
    for (double scale : {1.2, 1.5, 2.5})
        for (const Mat& prep : { gray, unsharp(gray) })
        {
            Mat up;
            resize(prep, up, Size(), scale, scale, INTER_CUBIC);
            GaussianBlur(up, up, Size(3, 3), 0);
            if ((data = tryDecode(up, qr)).size()) return data;
            Mat bw;
            threshold(up, bw, 0, 255, THRESH_BINARY | THRESH_OTSU);
            if ((data = tryDecode(bw, qr)).size()) return data;
            adaptiveThreshold(up, bw, 255, ADAPTIVE_THRESH_GAUSSIAN_C,
                              THRESH_BINARY, 51, 10);
            if ((data = tryDecode(bw, qr)).size()) return data;
        }
    return "";
}

/* ============================ 二维码文本 -> 地图 ============================ */
static bool isBlocked(int v) { return v == 0; }

struct GridMap
{
    int rows = 0, cols = 0;
    Point start, goal;
    vector<vector<int>> cost;
};

static bool parseQRString(const string& s, GridMap& m)
{
    size_t pos = s.find(':');
    if (pos == string::npos) return false;

    stringstream head(s.substr(0, pos));
    string tok;
    vector<int> hv;
    while (getline(head, tok, ','))
    {
        tok.erase(remove_if(tok.begin(), tok.end(), ::isspace), tok.end());
        if (!tok.empty()) hv.push_back(atoi(tok.c_str()));
    }
    if (hv.size() < 6) return false;
    m.rows = hv[0]; m.cols = hv[1];
    m.start = Point(hv[3], hv[2]);
    m.goal  = Point(hv[5], hv[4]);
    if (m.rows <= 0 || m.cols <= 0) return false;

    vector<int> flat;
    stringstream body(s.substr(pos + 1));
    while (body >> tok)
    {
        size_t dash = tok.find('-');
        if (dash == string::npos) return false;
        int v = atoi(tok.substr(0, dash).c_str());
        int n = atoi(tok.substr(dash + 1).c_str());
        for (int i = 0; i < n; ++i) flat.push_back(v);
    }
    if ((int)flat.size() < m.rows * m.cols) return false;

    m.cost.assign(m.rows, vector<int>(m.cols, 0));
    int k = 0;
    for (int r = 0; r < m.rows; ++r)
        for (int c = 0; c < m.cols; ++c)
            m.cost[r][c] = flat[k++];
    return true;
}

/* ============================ A* 最短路径 ============================ */
struct AStarNode
{
    int r, c, g, f;
    bool operator>(const AStarNode& o) const { return f > o.f; }
};
struct AStarResult
{
    bool found = false;
    int totalCost = 0;
    vector<Point> path;
};

static AStarResult astar(const GridMap& m)
{
    AStarResult res;
    const int R = m.rows, C = m.cols;
    auto inside = [&](int r, int c) { return r >= 0 && r < R && c >= 0 && c < C; };
    auto walk   = [&](int r, int c) { return inside(r, c) && !isBlocked(m.cost[r][c]); };

    if (!walk(m.start.y, m.start.x) || !walk(m.goal.y, m.goal.x)) return res;

    int minCost = 1 << 30;
    for (int r = 0; r < R; ++r)
        for (int c = 0; c < C; ++c)
            if (!isBlocked(m.cost[r][c])) minCost = min(minCost, m.cost[r][c]);
    auto h = [&](int r, int c) {
        return (abs(r - m.goal.y) + abs(c - m.goal.x)) * minCost;
    };

    priority_queue<AStarNode, vector<AStarNode>, greater<AStarNode>> open;
    vector<vector<int>> gbest(R, vector<int>(C, 1 << 30));
    vector<vector<pair<int,int>>> parent(R, vector<pair<int,int>>(C, {-1, -1}));
    vector<vector<bool>> closed(R, vector<bool>(C, false));

    int sr = m.start.y, sc = m.start.x, gr = m.goal.y, gc = m.goal.x;
    gbest[sr][sc] = 0;
    open.push({sr, sc, 0, h(sr, sc)});

    const int dr[] = { -1, 1, 0, 0 };
    const int dc[] = {  0, 0,-1, 1 };

    while (!open.empty())
    {
        AStarNode cur = open.top(); open.pop();
        if (closed[cur.r][cur.c]) continue;
        closed[cur.r][cur.c] = true;

        if (cur.r == gr && cur.c == gc)
        {
            res.found = true;
            res.totalCost = gbest[gr][gc];
            pair<int,int> p = { gr, gc };
            while (!(p.first == sr && p.second == sc))
            {
                res.path.push_back(Point(p.second, p.first));
                p = parent[p.first][p.second];
            }
            res.path.push_back(m.start);
            reverse(res.path.begin(), res.path.end());
            return res;
        }

        for (int d = 0; d < 4; ++d)
        {
            int nr = cur.r + dr[d], nc = cur.c + dc[d];
            if (!walk(nr, nc) || closed[nr][nc]) continue;
            int ng = gbest[cur.r][cur.c] + m.cost[nr][nc];
            if (ng < gbest[nr][nc])
            {
                gbest[nr][nc] = ng;
                parent[nr][nc] = { cur.r, cur.c };
                open.push({ nr, nc, ng, ng + h(nr, nc) });
            }
        }
    }
    return res;
}

static Mat drawMap(const GridMap& m, const AStarResult& res)
{
    const int CELL = 80, MARGIN = 40;
    Mat img(m.rows * CELL + 2 * MARGIN, m.cols * CELL + 2 * MARGIN, CV_8UC3,
            Scalar(245, 245, 245));

    for (int r = 0; r < m.rows; ++r)
        for (int c = 0; c < m.cols; ++c)
        {
            int x = MARGIN + c * CELL, y = MARGIN + r * CELL;
            Scalar fill = isBlocked(m.cost[r][c]) ? Scalar(40, 40, 40) : Scalar(255, 255, 255);
            rectangle(img, Rect(x, y, CELL, CELL), fill, -1);
            rectangle(img, Rect(x, y, CELL, CELL), Scalar(120, 120, 120), 1);
            char buf[8];
            snprintf(buf, sizeof(buf), "%d", m.cost[r][c]);
            putText(img, buf, Point(x + CELL / 2 - 8, y + CELL / 2 + 8),
                    FONT_HERSHEY_SIMPLEX, 0.55,
                    isBlocked(m.cost[r][c]) ? Scalar(255, 255, 255) : Scalar(90, 90, 90),
                    1, LINE_AA);
        }

    if (res.found)
        for (size_t i = 1; i < res.path.size(); ++i)
            line(img,
                 Point(MARGIN + res.path[i-1].x * CELL + CELL/2,
                       MARGIN + res.path[i-1].y * CELL + CELL/2),
                 Point(MARGIN + res.path[i].x   * CELL + CELL/2,
                       MARGIN + res.path[i].y   * CELL + CELL/2),
                 Scalar(0, 0, 255), 4, LINE_AA);

    auto center = [&](Point p) {
        return Point(MARGIN + p.x * CELL + CELL / 2, MARGIN + p.y * CELL + CELL / 2);
    };
    circle(img, center(m.start), 18, Scalar(0, 180, 0), -1, LINE_AA);
    putText(img, "S", center(m.start) + Point(-8, 7), FONT_HERSHEY_SIMPLEX,
            0.7, Scalar(255, 255, 255), 2, LINE_AA);
    circle(img, center(m.goal), 18, Scalar(255, 120, 0), -1, LINE_AA);
    putText(img, "E", center(m.goal) + Point(-8, 7), FONT_HERSHEY_SIMPLEX,
            0.7, Scalar(255, 255, 255), 2, LINE_AA);

    string info = res.found
        ? format("A* path cost = %d  steps = %d", res.totalCost, (int)res.path.size() - 1)
        : "A* path NOT found";
    putText(img, info, Point(MARGIN, 28), FONT_HERSHEY_SIMPLEX, 0.7,
            res.found ? Scalar(0, 0, 200) : Scalar(0, 0, 255), 2, LINE_AA);
    return img;
}

/* ===================================================================
 *  五、二维码识别阶段
 *  ------------------------------------------------------------------
 *  流程骨架沿用原版（锐度门槛 → 候选帧缓存 → 解码 → 命中即停），
 *  在此基础上做了三处提速（均可在终端日志里看到效果）：
 *    1. 定位：detectQRFast —— 跟踪 / 中央放大 / 全图兜底，见下方说明
 *    2. 解码：OpenCV 无 QUIRC 时全程 zbar，见 USE_OPENCV_DECODER
 *    3. 去重复：已检测到的角点直接传给解码，不再整帧重新检测
 * =================================================================== */
/* ============================ 二维码快速定位 ============================ */
/* 原来每帧都在整张 1280x720 上做原尺寸检测：2 米外的码只有几十到一百像素，
   OpenCV 检测器对这么小的码很吃力，经常检不出来 → 框出得晚、还会闪。
   改成三步，按"便宜且容易命中"的顺序找：
     ① 跟踪：上一帧已经框到，就只在那块小区域里找（最快，框不闪烁）
     ② 中央放大：裁出画面中央 60%，放大 2 倍再检测——小码变大后才检得出
     ③ 全图兜底：每 3 帧在整帧原尺寸上找一次，应对二维码不在中央的情况 */
struct QrTrack
{
    Rect roi;              // 跟踪区域（已外扩），为空表示当前没有在跟踪
    int  lost = 0;         // 连续丢失的帧数
    long calls = 0;        // 被调用次数
};

static bool detectQRFast(QRCodeDetector& qr, const Mat& gray, QrTrack& tr,
                         vector<Point2f>& pts, int& mode)
{
    ++tr.calls;
    mode = 0;
    const Rect full(0, 0, gray.cols, gray.rows);

    /* 根据命中的角点更新跟踪区域：取外接框中心，向外扩到边长的 2.5 倍 */
    auto remember = [&](const vector<Point2f>& p) {
        int minx = gray.cols, miny = gray.rows, maxx = 0, maxy = 0;
        for (const auto& q : p)
        {
            minx = min(minx, (int)floor(q.x)); miny = min(miny, (int)floor(q.y));
            maxx = max(maxx, (int)ceil(q.x));  maxy = max(maxy, (int)ceil(q.y));
        }
        const int half = std::max(maxx - minx, maxy - miny) * 5 / 4 + 8;
        const Point c((minx + maxx) / 2, (miny + maxy) / 2);
        tr.roi = Rect(c.x - half, c.y - half, half * 2, half * 2) & full;
        tr.lost = 0;
    };

    /* 画面里可能同时有多个二维码（海报、展板上也有）。单码检测会把不同码上的
       定位图案互相配对，结果一个都框不出来；所以先用多码检测全部找出，取离
       这张图中心最近的一个（目标码在画面中央）。多码检测失败再退回单码检测。
       这里用 Point2f 版本的 detect / detectMulti：角点带小数（亚像素），
       码只有 100 来个像素宽时，取整会带来零点几个模块的拉正误差 */
    auto findQuads = [&](const Mat& img, vector<Point2f>& out) -> bool {
        if (qr.detectMulti(img, out) && out.size() >= 4 && out.size() % 4 == 0)
        {
            const Point2f cen(img.cols / 2.0f, img.rows / 2.0f);
            int best = 0;
            double bestD = 1e18;
            for (size_t k = 0; k < out.size(); k += 4)
            {
                Point2f c(0.f, 0.f);
                for (int j = 0; j < 4; ++j) c += out[k + j];
                c *= 0.25f;
                const double d = norm(c - cen);
                if (d < bestD) { bestD = d; best = (int)k; }
            }
            vector<Point2f> sel(out.begin() + best, out.begin() + best + 4);
            out.swap(sel);
            return true;
        }
        return qr.detect(img, out) && out.size() == 4;
    };

    /* ① 跟踪：只在上次的框附近找 */
    if (tr.roi.area() > 0)
    {
        vector<Point2f> p;
        if (findQuads(gray(tr.roi), p))
        {
            const Point2f tl(tr.roi.tl());
            for (auto& q : p) q += tl;
            pts = p; mode = 1; remember(pts);
            return true;
        }
        if (++tr.lost > 5) tr.roi = Rect();      // 连丢 5 帧就放弃跟踪
    }

    /* ② 中央区域裁剪后放大再检测。720p 放大 2 倍；1080p 本身像素够，不放大
       （放大后图太大，检测反而变慢） */
    {
        const int w = gray.cols * 3 / 5, h = gray.rows * 3 / 5;
        const Rect c((gray.cols - w) / 2, (gray.rows - h) / 2, w, h);
        const double f = (gray.cols >= 1900) ? 1.0 : 2.0;
        Mat up;
        resize(gray(c), up, Size(), f, f, INTER_CUBIC);
        vector<Point2f> p;
        if (findQuads(up, p))
        {
            for (auto& q : p) { q.x = (float)(q.x / f + c.x); q.y = (float)(q.y / f + c.y); }
            pts = p; mode = 2; remember(pts);
            return true;
        }
    }

    /* ③ 全图兜底（每 3 帧一次，避免每帧都付整帧检测的代价） */
    if (tr.calls % 3 == 0 && findQuads(gray, pts))
    {
        mode = 3; remember(pts);
        return true;
    }
    return false;
}

static bool qrStage(VideoCapture& cap, string& qrText)
{
    /* 打开摄像头：在第一次 read 之前把分辨率设好（推流中途改分辨率经常不生效） */
    cap.release();
    int got = 0;
    g_qrNote = "二维码扫描进行中（程序在扫描途中终止）";     /* 后面每个正常出口都会改成具体原因 */
    cap = openQrCamera(got);
    if (!cap.isOpened())
    {
        cerr << "[错误] 摄像头打不开（V4L2 与自动协商两种后端都失败）" << endl;
        g_qrNote = "摄像头打不开，没有解出二维码";
        return false;
    }
    cout << "[信息] 实际分辨率 " << (int)cap.get(CAP_PROP_FRAME_WIDTH)
         << "x" << (int)cap.get(CAP_PROP_FRAME_HEIGHT)
         << "，预热 1 秒读到 " << got << " 帧"
         << (got < 15 ? "（帧率偏低，二维码解码节奏会变慢）" : "") << endl;
    QRCodeDetector qr;
    cout << "摄像头已打开，请将二维码正对镜头，保持稳定... 按 ESC 退出\n";

    // ---- 候选帧缓存：保留锐度最高的 3 个已检测帧 ----
    struct Cand { double sharp; vector<Point2f> quad; Mat gray; };
    vector<Cand> cands;
    long frameNo = 0, lastAttempt = -100;
    /* 低于此值说明太模糊。原值 18 在 2 米场景实测只有 19，稍一波动就整帧跳过
       检测，这里放宽到 8：宁可多检几次，也不要该检的时候不检 */
    const double SHARP_MIN = 8.0;
    QrTrack track;
    Mat lastFrame;                                  // 失败时留作现场

    /* 耗时统计：每 5 秒打印一次，便于判断慢在哪一步 */
    const int64_t tStart = nowMs();
    double detectMs = 0, decodeMs = 0;
    int    detectN = 0, decodeN = 0;
    int64_t tLastLog = tStart, tLastGood = tStart;

    /* 卡死看门狗：超过 8 秒没有任何进展，就打印卡在哪一步并存图退出 */
    startWatchdog(8000);

    while (true)
    {
        Mat frame;
        touchProgress("读帧");                      // 卡在这里 = 摄像头不出画面
        if (!cap.read(frame) || frame.empty())
        {
            /* 读帧失败不能原地空转。以前要连败 200 次才报错，一次最长要等 10 秒，
               窗口会僵住好几分钟被系统判成"无响应"；改成超过 3 秒拿不到帧就报错 */
            if (nowMs() - tLastGood > 3000)
            {
                cerr << "[错误] 摄像头超过 3 秒没有送出画面（虚拟机里的 USB 摄像头卡住了），共读到 "
                     << frameNo << " 帧" << endl;
                saveImage(lastFrame, "qr_fail", "摄像头停止出画面前的最后一帧");
                g_qrNote = "摄像头停止出画面，扫码中止（未解出）";
                destroyAllWindows();
                return false;
            }
            sleepMs(5);
            continue;
        }
        tLastGood = nowMs();
        ++frameNo;
        lastFrame = frame.clone();                    // 完整拷贝：留一张不带框、不带字的干净现场图
        setGuardImg(lastFrame);

        Mat gray;
        cvtColor(frame, gray, COLOR_BGR2GRAY);
        double sharp = sharpnessOf(gray);
        string hint = format("sharpness=%.0f", sharp);
        Scalar hintColor(180, 180, 180);

        vector<Point2f> pts;
        int mode = 0;
        bool detected = false;
        float side = 0;                              // 码在画面里的边长（像素）
        if (sharp >= SHARP_MIN)
        {
            touchProgress("定位");
            const int64_t t0 = nowMs();
            detected = detectQRFast(qr, gray, track, pts, mode);
            detectMs += nowMs() - t0; ++detectN;
        }

        if (sharp < SHARP_MIN)
        {
            hint += "  TOO BLURRY - hold steady";
            hintColor = Scalar(0, 100, 255);
        }
        else if (!detected)
        {
            hint += "  No QR in frame";
        }
        else
        {
            polylines(frame, toDrawPts(pts), true, Scalar(0, 255, 255), 2);
            side = quadSide(pts);
            hint += mode == 1 ? "  QR locked [track]" :
                     mode == 2 ? "  QR locked [center x2]" : "  QR locked [full]";
            hintColor = Scalar(0, 255, 255);

            // 维护锐度 top-3 候选缓存
            Cand cand{ sharp, pts, gray.clone() };
            cands.push_back(cand);
            sort(cands.begin(), cands.end(),
                 [](const Cand& a, const Cand& b) { return a.sharp > b.sharp; });
            if (cands.size() > 3) cands.pop_back();
        }

        /* 解码：已经框到的帧立刻解码（角点直接传进去，不再重复整帧检测）；
           没框到时每帧做一次最便宜的"原图直解"，每 6 帧才做一次全图尝试
           （全图放大那一步很重，做太勤窗口会卡住不刷新） */
        int64_t tDecode = -1;
        if (detected)
        {
            touchProgress("解码");
            tDecode = nowMs();
            lastAttempt = frameNo;
            qrText = decodeFrameSmart(gray, qr, &pts);
        }
        else if (frameNo - lastAttempt >= 6)
        {
            touchProgress("解码-全图");
            tDecode = nowMs();
            lastAttempt = frameNo;
            qrText = decodeFrameSmart(gray, qr);
            if (qrText.empty() && !cands.empty())
                qrText = decodeFrameSmart(cands.front().gray, qr, &cands.front().quad);
        }
        else
        {
            /* 便宜的一步：不放大、不检测，直接让 zbar 扫一遍原图 */
            touchProgress("解码-原图");
            tDecode = nowMs();
#ifdef HAVE_ZBAR
            if (!USE_OPENCV_DECODER) qrText = zbarDecode(gray);
            else
#endif
                qrText = decodeFrameSmart(gray, qr);
        }
        if (tDecode >= 0) { decodeMs += nowMs() - tDecode; ++decodeN; }

        /* 每 5 秒（或每 30 帧）打印一次状态：帧率低的时候也要能看到它还活着 */
        if (frameNo % 30 == 0 || nowMs() - tLastLog >= 5000)
        {
            tLastLog = nowMs();
            const double sec = (nowMs() - tStart) / 1000.0;
            cout << format("[二维码] 已运行 %.1fs  共 %ld 帧（%.1f fps）  定位均耗 %.0f ms  解码均耗 %.0f ms",
                           sec, frameNo, frameNo / std::max(sec, 1e-3),
                           detectN ? detectMs / detectN : 0.0,
                           decodeN ? decodeMs / decodeN : 0.0) << endl;
        }

        putText(frame, qrText.empty() ? hint : "QR decoded!",
                Point(20, 40), FONT_HERSHEY_SIMPLEX, 0.85,
                qrText.empty() ? hintColor : Scalar(0, 255, 0), 2, LINE_AA);
        if (detected && side > 0)
        {
            /* 第二行直接显示码有多大。经验值：码的边长低于约 150 像素时，
               40 多个模块的码每个模块不到 4 像素，基本解不出来 */
            char line[160];
            snprintf(line, sizeof(line), "QR size %.0f px  %s", side,
                     side < 150 ? "(too small: print bigger / move closer)" : "");
            putText(frame, line, Point(20, 85), FONT_HERSHEY_SIMPLEX, 0.8,
                    side < 150 ? Scalar(0, 100, 255) : Scalar(0, 255, 255), 2, LINE_AA);
        }
        touchProgress("显示");
        imshow("Camera (ESC to quit, s to save frame)", frame);

        if (!qrText.empty())
        {
            cout << "二维码内容: " << qrText << "\n";
            cout << format("[二维码] 从开始到解出用时 %.2f 秒，共 %ld 帧",
                           (nowMs() - tStart) / 1000.0, frameNo) << endl;
            saveImage(frame, "qr_ok", "二维码识别完成帧");
            g_qrNote = "已解出二维码";
            break;
        }
        int key = waitKey(20);
        if (key == 27)
        {
            cout << "手动退出，未识别到二维码\n";
            saveImage(lastFrame, "qr_fail", "二维码阶段手动退出时的画面（无框无字，可离线测试）");
            /* 再存一张"解码器眼里的码"：拉正放大 4 倍。解不出来时看这张图最直接 */
            if (!cands.empty())
            {
                vector<Point2f> q;
                orderQuad(cands.front().quad, q);
                saveImage(warpQuadTo(cands.front().gray, q, cvRound(quadSide(q) * 4)),
                          "qr_rect", "解出失败：拉正放大后的码（离线分析用）");
            }
            else
                cout << "[存图] 这段时间没有一帧框到二维码，没有可存的拉正图\n";
            g_qrNote = "手动按 ESC 退出，未解出二维码";
            destroyAllWindows();
            return false;
        }
        if (key == 's') {                               // 保存当前帧用于离线调试
            imwrite("last_frame.png", lastFrame);
            cout << "当前帧已保存为 last_frame.png（不带框和字，可用  程序名 last_frame.png  离线测试）\n";
        }
    }
    destroyAllWindows();
    return !qrText.empty();
}

/* 离线测试：程序名后面跟一张图片路径（例如 result/qr_fail_xxx.png），
   不开摄像头、不动串口，只在这张图上跑一遍"定位 + 解码"。
   用来不占现场、反复调解码参数：解不出时会把拉正放大后的码存成 result/qr_offline_rect.png */
static int qrOfflineTest(const string& path)
{
    Mat src = imread(path);
    if (src.empty())
    {
        cerr << "[离线] 读不到图片: " << path << endl;
        return 4;
    }
    Mat gray;
    cvtColor(src, gray, COLOR_BGR2GRAY);

    QRCodeDetector qr;
    QrTrack tr;
    vector<Point2f> pts, quad;
    int mode = 0;
    bool ok = detectQRFast(qr, gray, tr, pts, mode);
    if (!ok) ok = qr.detect(gray, pts) && pts.size() == 4;
    if (!ok)
    {
        cerr << "[离线] 这张图上没找到二维码角点" << endl;
        return 5;
    }
    orderQuad(pts, quad);
    const float side = quadSide(quad);
    cout << "[离线] 找到二维码，边长约 " << (int)side << " 像素"
         << (side < 150 ? "（偏小，通常解不出）" : "") << endl;

    polylines(src, toDrawPts(quad), true, Scalar(0, 255, 255), 2);
    saveImage(src, "qr_offline_box", "离线测试：定位框");
    saveImage(warpQuadTo(gray, quad, cvRound(side * 4)),
              "qr_offline_rect", "离线测试：拉正放大后的码");

    const int64_t t0 = nowMs();
    const string data = decodeFrameSmart(gray, qr, &quad);
    cout << "[离线] 解码耗时 " << (nowMs() - t0) << " ms" << endl;
    if (data.empty())
    {
        cout << "[离线] 解码失败" << endl;
        return 6;
    }
    cout << "[离线] 解码成功，内容:\n" << data << "\n";
    return 0;
}
/* ============================ 运动控制 ============================ */
static void sendCmd(SimpleSerial& s, const char* cmd, const char* desc)
{
    cout << "[串口] " << desc << " -> \"" << cmd << "\"" << endl;
    if (!s.isOpen()) { cout << "        串口未打开，跳过" << endl; return; }
    if (!s.writeLine(cmd)) cout << "        发送失败" << endl;
}

/* 转 ms 毫秒然后停：发方向 -> 等 -> 发 P */
static void turnFor(SimpleSerial& s, const char* dir, int ms, const char* desc)
{
    cout << "[动作] " << desc << "（" << ms << " ms）" << endl;
    sendCmd(s, dir, desc);
    sleepMs(ms);
    sendCmd(s, CMD_STOP, "停止");
}

/* ============================ 主流程 ============================ */
static int runFlow(int argc, char** argv)
{
    string motorDev = "/dev/ttyUSB0";
    for (int i = 1; i < argc; ++i)
    {
        string a = argv[i];
        /* 参数是图片：进入离线测试，不开摄像头、不动串口 */
        string low = a;
        transform(low.begin(), low.end(), low.begin(),
                  [](unsigned char c) { return (char)tolower(c); });
        auto endsWith = [&](const char* e) {
            const size_t n = strlen(e);
            return low.size() > n && low.compare(low.size() - n, n, e) == 0;
        };
        if (endsWith(".png") || endsWith(".jpg") || endsWith(".jpeg") || endsWith(".bmp"))
        {
            ensureResultDir();
            const int rc = qrOfflineTest(a);
            printSaved("离线测试结束（没有开摄像头，也没有下发电机指令）");
            return rc;
        }
        if (!a.empty() && a[0] == '/') motorDev = a;
    }

    ensureResultDir();

    cout << "==================================================" << endl;
    cout << " 自动迫击炮全流程" << endl;
    cout << "==================================================" << endl;
    cout << "[信息] 存图目录: " << resultDirAbs() << endl;

    /* ---- 串口 ---- */
    SimpleSerial motor;
    if (motor.openPort(motorDev, SERIAL_BAUD, SERIAL_RAISE_DTR))
        cout << "[信息] 串口已打开: " << motorDev << " @" << SERIAL_BAUD << endl;
    else
        cout << "[警告] 串口打开失败: " << motorDev << "（后续动作只打印，不下发）" << endl;

    /* ---- 摄像头 ---- */
    VideoCapture cap = openCamera();
    if (!cap.isOpened())
    {
        cerr << "[错误] 摄像头打不开，流程没有开始" << endl;
        printSaved("摄像头打不开，流程未开始");
        return -1;
    }
    cap.set(CAP_PROP_FPS, TARGET_FPS);

    /* ================= ① 先向右转 ================= */
    cout << "\n--- ① 先向右转 ---" << endl;
    turnFor(motor, CMD_RIGHT, TURN_TO_RIGHT_MS, "向右转");

    /* ================= ② 识别 left / right ================= */
    cout << "\n--- ② 识别 left / right ---" << endl;
    string direction;
    Mat detectFrame;
    if (!detectDirection(cap, direction, detectFrame))
    {
        cerr << "[提示] 手动退出（ESC），未得到 left/right，流程终止（退出码 2）" << endl;
        cap.release();
        destroyAllWindows();
        printSaved("图案识别阶段手动退出，流程未走完");
        return 2;
    }
    cout << "[结果] 识别方向 = " << direction << endl;

    const bool isLeft = (direction == "left");

    /* ================= ③ 按结果转向 ================= */
    cout << "\n--- ③ 按识别结果转向 ---" << endl;
    const int aimMs = isLeft ? TURN_LEFT_LONG_MS : TURN_LEFT_SHORT_MS;
    turnFor(motor, CMD_LEFT, aimMs,
            isLeft ? "识别 left，向左转（长）" : "识别 right，向左转（短）");

    /* ============ ④ 同时开始供弹与发射，持续 20 秒 ============ */
    cout << "\n--- ④ 供弹 + 发射，持续 " << FIRE_DURATION_MS / 1000 << " 秒 ---" << endl;
    sendCmd(motor, CMD_FEED_ON, "开始供弹");
    sendCmd(motor, CMD_FIRE_ON, "开始发射（摩擦轮满速）");

    /* 20 秒持续过程中每 5 秒打印一次进度，方便盯着看 */
    for (int elapsed = 0; elapsed < FIRE_DURATION_MS; elapsed += 1000)
    {
        sleepMs(1000);
        if ((elapsed + 1000) % 5000 == 0)
            cout << "        已发射 " << (elapsed + 1000) / 1000 << " 秒 / "
                 << FIRE_DURATION_MS / 1000 << " 秒" << endl;
    }

    /* 20 秒到：停供弹、停摩擦轮 */
    sendCmd(motor, CMD_FEED_OFF, "停止供弹");
    sendCmd(motor, CMD_FIRE_OFF, "停止发射（摩擦轮停）");

    /* ================= ⑤ 发射后复位转向 ================= */
    cout << "\n--- ⑤ 发射后复位转向 ---" << endl;
    const int backMs = isLeft ? TURN_LEFT_SHORT_MS : TURN_LEFT_LONG_MS;
    turnFor(motor, CMD_LEFT, backMs,
            isLeft ? "识别 left，向左转（短）" : "识别 right，向左转（长）");

    /* ================= ⑥ 扫描二维码 + A* ================= */
    cout << "\n--- ⑥ 扫描二维码 ---" << endl;
    string qrText;
    const bool qrOk = qrStage(cap, qrText);
    if (!qrOk)
        cout << "[提示] 二维码阶段没有解出内容：跳过 A*，本次不会生成路径图" << endl;

    cout << "\n===== 二维码文本 =====\n" << qrText << "\n======================\n";

    // ---- 解析 -> A* -> 绘图 ----
    GridMap map;
    if (!qrOk)
    {
        /* 上面已经提示过，这里什么都不做 */
    }
    else if (!parseQRString(qrText, map))
    {
        /* 解析失败：把原始文本存进 result，方便对照格式排查 */
        string txt = resultPath("qr_text");
        txt = txt.substr(0, txt.size() - 4) + ".txt";
        FILE* fp = fopen(txt.c_str(), "w");
        if (fp) { fputs(qrText.c_str(), fp); fclose(fp); }
        cerr << "[错误] 二维码解出了，但文本解析失败（不是 地图格式），本次不生成路径图\n";
        cerr << "       原始文本已存到: " << resultDirAbs() << "/" << txt.substr(7) << endl;
    }
    else
    {
        cout << "地图 " << map.rows << "x" << map.cols
             << "  起点(行,列)=(" << map.start.y << "," << map.start.x << ")"
             << "  终点(行,列)=(" << map.goal.y << "," << map.goal.x << ")\n";

        AStarResult res = astar(map);
        if (res.found)
        {
            cout << "A* 找到最短路径！总代价 = " << res.totalCost
                 << "，路径步数 = " << res.path.size() - 1 << "\n路径(行,列): ";
            for (const auto& p : res.path) cout << "(" << p.y << "," << p.x << ") ";
            cout << "\n";
        }
        else
        {
            cout << "A* 未找到可达路径（终点被障碍封锁）\n";
        }

        Mat vis = drawMap(map, res);
        imshow("A* Shortest Path", vis);
        saveImage(vis, "path", "A* 结果图");   // 原版是 imwrite("shortest_path.png", vis)
        waitKey(RESULT_SHOW_MS);               // 原版是 waitKey(0)，这里不等按键
    }

    /* ================= ⑦ 扫完码向右转后停止 ================= */
    cout << "\n--- ⑦ 向右转 ---" << endl;
    turnFor(motor, CMD_RIGHT, TURN_AFTER_QR_MS, "向右转");

    /* ================= 结束 ================= */
    cout << "\n==================================================" << endl;
    cout << " 流程结束" << endl;
    cout << "   识别方向 : " << direction << endl;
    printSaved(qrOk ? "" : "二维码未解出，流程按\"未识别\"走完");
    cout << "==================================================" << endl;

    cap.release();
    destroyAllWindows();
    return qrOk ? 0 : 3;
}

/* 整个流程包一层异常捕获：OpenCV 抛异常时不会一声不响地闪退，
   而是打印出是哪一步出的错 */
int main(int argc, char** argv)
{
    try
    {
        return runFlow(argc, argv);
    }
    catch (const cv::Exception& e)
    {
        cerr << "[异常] OpenCV 出错: " << e.what() << endl;
        printSaved("OpenCV 抛出异常，程序在异常处终止（见上方 [异常] 行）");
        return 10;
    }
    catch (const std::exception& e)
    {
        cerr << "[异常] " << e.what() << endl;
        printSaved("程序抛出异常，流程在异常处终止（见上方 [异常] 行）");
        return 11;
    }
}
