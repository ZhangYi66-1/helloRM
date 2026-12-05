/*
 * ============================================================================
 *  vision_common.h —— 两个程序（shape_detect / qr_scan）共用的部分
 * ============================================================================
 *  包含：头文件、可调参数、计时/存图工具、曝光、摄像头打开。
 *  两个程序都不用串口：只接摄像头，结果图存到程序工作目录下的 result/。
 *
 *  输出文件（result/ 不存在会自动创建）：
 *      result/detect_<时间>.png       图案识别完成帧（绿框 + 方向标注）
 *      result/detect_fail_<时间>.png  图案识别按 ESC 退出时的最后一帧
 *      result/qr_ok_<时间>.png        二维码解出时的画面
 *      result/path_<时间>.png         A* 最短路径结果图
 *      result/qr_fail_<时间>.png      二维码按 ESC 退出时的干净画面
 *      result/qr_rect_<时间>.png      解出失败时拉正放大的码（分析用）
 * ============================================================================
 */

#ifndef VISION_COMMON_H
#define VISION_COMMON_H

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
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>
#include <ctime>

using namespace cv;
using namespace std;

/* ============================ 可调参数 ============================ */
static const int    TARGET_FPS        = 30;      /* 识别帧率上限 */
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

#endif  /* VISION_COMMON_H */
