/*
 * ============================================================================
 *  qr_scan.cpp —— 二维码扫描 + A* 最短路径
 * ============================================================================
 *  用法：
 *      ./qr_scan                    打开摄像头（自动选最高可用分辨率），解出后存图并退出
 *      ./qr_scan 某张图.png          不开摄像头，只在这张图上定位 + 解码（离线测试）
 *
 *  窗口里 ESC = 退出，s = 保存当前干净帧为 last_frame.png。退出码：
 *      0 成功   3 没解出二维码（含按 ESC）   7 解出了但不是地图格式
 *      4 读不到图片   5 图片里没找到二维码   6 离线解码失败   10 / 11 程序异常
 * ============================================================================
 */

#include "vision_common.h"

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


/* ============================ 主流程 ============================ */
/* 扫码 -> 解析 -> A* -> 画路径图。返回值即退出码 */
static int runScan()
{
    VideoCapture cap;                 /* qrStage 内部会自己打开摄像头（按最高可用分辨率） */
    string qrText;
    const bool qrOk = qrStage(cap, qrText);

    if (!qrOk)
    {
        cout << "[提示] 没有解出二维码内容：跳过 A*，本次不会生成路径图" << endl;
        cap.release();
        printSaved("");
        return 3;
    }

    cout << "\n===== 二维码文本 =====\n" << qrText << "\n======================\n";
    GridMap map;
    if (!parseQRString(qrText, map))
    {
        /* 解析失败：把原始文本存进 result，方便对照格式排查 */
        string txt = resultPath("qr_text");
        txt = txt.substr(0, txt.size() - 4) + ".txt";
        FILE* fp = fopen(txt.c_str(), "w");
        if (fp) { fputs(qrText.c_str(), fp); fclose(fp); }
        cerr << "[错误] 二维码解出了，但文本解析失败（不是 地图格式），本次不生成路径图\n";
        cerr << "       原始文本已存到: " << resultDirAbs() << "/" << txt.substr(7) << endl;
        cap.release();
        printSaved("二维码解出了，但内容不是地图格式，没有生成路径图");
        return 7;
    }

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
    saveImage(vis, "path", "A* 结果图");
    waitKey(RESULT_SHOW_MS);          // 结果图停留一会儿，不等按键
    cap.release();
    destroyAllWindows();
    printSaved("");
    return 0;
}

static int runQr(int argc, char** argv)
{
    ensureResultDir();

    for (int i = 1; i < argc; ++i)
    {
        string a = argv[i];
        /* 参数是图片：进入离线测试，不开摄像头 */
        string low = a;
        transform(low.begin(), low.end(), low.begin(),
                  [](unsigned char c) { return (char)tolower(c); });
        auto endsWith = [&](const char* e) {
            const size_t n = strlen(e);
            return low.size() > n && low.compare(low.size() - n, n, e) == 0;
        };
        if (endsWith(".png") || endsWith(".jpg") || endsWith(".jpeg") || endsWith(".bmp"))
        {
            const int rc = qrOfflineTest(a);
            printSaved("离线测试结束（没有开摄像头）");
            return rc;
        }
    }

    cout << "==================================================" << endl;
    cout << " 二维码扫描 + A* 最短路径（只接摄像头，不用串口）" << endl;
    cout << "==================================================" << endl;
    cout << "[信息] 存图目录: " << resultDirAbs() << endl;
    return runScan();
}

/* 整个流程包一层异常捕获：OpenCV 抛异常时打印是哪一步出的错，不闪退 */
int main(int argc, char** argv)
{
    try
    {
        return runQr(argc, argv);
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
