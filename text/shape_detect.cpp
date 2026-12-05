/*
 * ============================================================================
 *  shape_detect.cpp —— 图案识别（判断 left / right）
 * ============================================================================
 *  用法：
 *      ./shape_detect                 打开摄像头，识别到就存图并退出
 *      ./shape_detect 某张图.png        不开摄像头，只在这张图上识别
 *
 *  窗口里 ESC = 退出。退出码：
 *      0 成功   2 按 ESC 退出（没识别到）   -1 摄像头打不开
 *      4 读不到图片   6 图片里没找到图案   10 / 11 程序异常
 * ============================================================================
 */

#include "vision_common.h"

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


/* ============================ 主流程 ============================ */
static int runShape(int argc, char** argv)
{
    ensureResultDir();
    g_qrNote = "";

    cout << "==================================================" << endl;
    cout << " 图案识别（只接摄像头，不用串口）" << endl;
    cout << "==================================================" << endl;
    cout << "[信息] 存图目录: " << resultDirAbs() << endl;

    /* 参数是一张图片：离线识别，不开摄像头 */
    for (int i = 1; i < argc; ++i)
    {
        string low = argv[i];
        transform(low.begin(), low.end(), low.begin(),
                  [](unsigned char c) { return (char)tolower(c); });
        if (low.size() > 4 && (low.substr(low.size() - 4) == ".png" || low.substr(low.size() - 4) == ".jpg"
                             || low.substr(low.size() - 4) == ".bmp" || low.substr(low.size() - 5) == ".jpeg"))
        {
            Mat img = imread(argv[i]);
            if (img.empty()) { cerr << "[离线] 读不到图片: " << argv[i] << endl; return 4; }
            DetectedShapes cur = detectShapes(img);
            if (!cur.valid) { cerr << "[离线] 这张图上没找到图案" << endl; return 6; }
            cout << "[离线] 识别方向 = " << judge(img, cur) << endl;
            saveImage(img, "detect_offline", "离线识别结果图");
            printSaved("离线识别结束（没有开摄像头）");
            return 0;
        }
    }

    VideoCapture cap = openCamera();
    if (!cap.isOpened())
    {
        cerr << "[错误] 摄像头打不开，识别没有开始" << endl;
        printSaved("摄像头打不开，识别未开始");
        return -1;
    }
    cap.set(CAP_PROP_FPS, TARGET_FPS);

    string direction;
    Mat annotated;
    if (!detectDirection(cap, direction, annotated))
    {
        cap.release();
        destroyAllWindows();
        printSaved("图案识别阶段手动退出，没有得出方向");
        return 2;
    }
    cap.release();

    cout << "[结果] 识别方向 = " << direction << endl;
    imshow("Result (left / right)", annotated);       // 结果图停留一会儿
    waitKey(RESULT_SHOW_MS);
    destroyAllWindows();
    printSaved("");
    return 0;
}

/* 整个流程包一层异常捕获：OpenCV 抛异常时打印是哪一步出的错，不闪退 */
int main(int argc, char** argv)
{
    try
    {
        return runShape(argc, argv);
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
