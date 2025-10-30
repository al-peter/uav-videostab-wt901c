// ===== FULL FILE: main.cpp (Gyro-only, no compass dependency) =====
#include <opencv2/opencv.hpp>
#include <QCoreApplication>
#include <iostream>
#include <thread>
#include <cmath>
#include <mutex>
#include <algorithm>
#include "wt901cttl.h"

using namespace cv;
using namespace std;

// ---------------- Tunables ----------------
static constexpr double HFOV_deg = 110.0;
static constexpr double VFOV_deg = 55.0;
static constexpr double ZOOM     = 0.96;

// Per-axis sign & gain
#define SIGN_DX   (-1)   // yaw right  => image shift LEFT (we push right => dx>0)
#define SIGN_DY   (-1)   // pitch up   => image shift DOWN (we push up   => dy<0)
#define SIGN_ROT  (-1)   // roll CW    => image rotate CCW

#define GAIN_DX   (1.5)  // *** yaw disabled by default (compass broken). Set >0 to enable but lower to 1.0-1.5 to avoid errors
#define GAIN_DY   (2.0)
#define GAIN_ROT  (1.0)

// Filtering
#define EMA_ALPHA 0.70
#define DEAD_DEG  0.30

// Options
#define USE_YAW        1   // 0 = ignore yaw entirely; 1 = allow yaw stabilization
#define USE_AUTO_ZOOM  0   // 1 = dynamic zoom based on dx/dy magnitude

/* +90 nado pri kriplenii modulia y-left, x-up, z-forward.
   esli osi modulya sovpadayut s osiami opencv (x-right, y-down(sx)/up(-sx), z-forward) - to MOUNT_* = 0 */

// Mount (sensor->camera) alignment (deg)
#define MOUNT_ROLL_DEG   (+90.0)  // 0 - camera on its side: try +90, if axes swapped, try -90
#define MOUNT_PITCH_DEG  (+90.0)
#define MOUNT_YAW_DEG    (0.0)

// ---------------- GStreamer sink ----------------
static inline string buildGstPipeline(int w, int h, double fps, const string& host, int port) {
    ostringstream oss;
    oss << "appsrc is-live=true format=time do-timestamp=true block=false max-bytes=0 "
        << "caps=video/x-raw,format=BGR,width=" << w
        << ",height=" << h << ",framerate=" << (int)fps << "/1 ! "
        << "queue max-size-buffers=1 leaky=downstream ! "
        << "videoconvert ! video/x-raw,format=NV12 ! "
        << "mpph264enc bps=2500000 gop=5 rc-mode=cbr profile=baseline ! "
        << "h264parse config-interval=1 ! "
        << "rtph264pay pt=96 config-interval=1 mtu=1200 ! "
        << "queue max-size-buffers=1 leaky=downstream ! "
        << "udpsink host=" << host << " port=" << port << " sync=false";
    return oss.str();
}

// ---------------- Latest samples ----------------
static mutex g_last_mtx;
static GyroSample g_lastGyro {0,0,0,0};
static bool       g_haveGyro = false;

static AttSample  g_lastAngles {0,0,0,0};
static bool       g_haveAngles = false;

// ---------------- Hook ----------------
class ImuHook : public QObject {
    Q_OBJECT
public slots:
    void onGyro(const GyroSample& g){
        lock_guard<mutex> lk(g_last_mtx);
        g_lastGyro = g;
        g_haveGyro = true;
    }
    void onAngles(const AttSample& a){
        lock_guard<mutex> lk(g_last_mtx);
        g_lastAngles = a;
        g_haveAngles = true;
    }
};
#include "main.moc"

// ------------- Rotation helpers -------------
static inline Mat Rz(double a){ double c=cos(a), s=sin(a); return (Mat_<double>(3,3)<< c,-s,0, s,c,0, 0,0,1); }
static inline Mat Rx(double a){ double c=cos(a), s=sin(a); return (Mat_<double>(3,3)<< 1,0,0, 0,c,-s, 0,s,c); }
static inline Mat Ry(double a){ double c=cos(a), s=sin(a); return (Mat_<double>(3,3)<< c,0,s, 0,1,0, -s,0,c); }

static inline Mat R_mount(){
    const double rz = MOUNT_ROLL_DEG  * M_PI/180.0;
    const double rx = MOUNT_PITCH_DEG * M_PI/180.0;
    const double ry = MOUNT_YAW_DEG   * M_PI/180.0;
    return Rz(rz) * Rx(rx) * Ry(ry);
}

int main(int argc, char** argv){
    QCoreApplication app(argc, argv);
    qRegisterMetaType<AttSample>("AttSample");
    qRegisterMetaType<GyroSample>("GyroSample");

    // ---- IMU ----
    WT901CTTL imu("/dev/ttyS3");
    if (!imu.openPort()) { cerr<<"IMU open failed\n"; return -1; }

    ImuHook hook;
    QObject::connect(&imu, &WT901CTTL::gyroSample,     &hook, &ImuHook::onGyro,   Qt::DirectConnection);
    QObject::connect(&imu, &WT901CTTL::attitudeSample, &hook, &ImuHook::onAngles, Qt::DirectConnection);

    // ---- OpenCV Capture ----
    const string src = (argc>1) ? argv[1] : "";
    VideoCapture cap;
    bool isCamera = src.empty();

    int    W = 1280, H = 720;
    double FPS = 30.0;

    auto open_cam = [&](const string& dev)->bool{
        if (!cap.open(dev, CAP_V4L2)) return false;
        cap.set(CAP_PROP_FOURCC, VideoWriter::fourcc('M','J','P','G'));
        cap.set(CAP_PROP_FRAME_WIDTH,  W);
        cap.set(CAP_PROP_FRAME_HEIGHT, H);
        cap.set(CAP_PROP_FPS,          30);
        cap.set(CAP_PROP_BUFFERSIZE,   2);
        int fourcc = (int)cap.get(CAP_PROP_FOURCC);
        char cc[] = {(char)(fourcc & 255), (char)((fourcc >> 8) & 255),
                     (char)((fourcc >> 16) & 255), (char)((fourcc >> 24) & 255), 0};
        W   = (int)cap.get(CAP_PROP_FRAME_WIDTH);
        H   = (int)cap.get(CAP_PROP_FRAME_HEIGHT);
        FPS = cap.get(CAP_PROP_FPS); if (FPS <= 0) FPS = 30.0;
        cout << "Camera: " << W << "x" << H << " @ " << FPS << " fps, FOURCC=" << cc << endl;
        return true;
    };

    if (isCamera) {
        if (!open_cam("/dev/video0")) {
            cerr << "Failed to open /dev/video0, trying /dev/video1..." << endl;
            if (!open_cam("/dev/video1")) { cerr << "Failed to open both cameras\n"; return -1; }
        }
    } else {
        cout << "Opening video file: " << src << endl;
        if (!cap.open(src)) { cerr<<"Failed to open file\n"; return -1; }
        W   = (int)cap.get(CAP_PROP_FRAME_WIDTH);
        H   = (int)cap.get(CAP_PROP_FRAME_HEIGHT);
        FPS = cap.get(CAP_PROP_FPS); if (FPS <= 0) FPS = 30.0;
    }

    // ---- GStreamer sink ----
    const string pipeline = buildGstPipeline(W, H, FPS, "169.254.28.59", 5601);
    VideoWriter writer(pipeline, CAP_GSTREAMER, FPS, Size(W, H), true);
    if (!writer.isOpened()) { cerr << "Failed to open GStreamer pipeline!" << endl; return -1; }

    // ---- FOV -> pixels scale ----
    const double fx = (W*0.5) / tan((HFOV_deg*M_PI/180.0)*0.5);
    const double fy = (H*0.5) / tan((VFOV_deg*M_PI/180.0)*0.5);

    // ---- Timebase ----
    auto t0 = chrono::steady_clock::now();
    auto sec = [&]{ return chrono::duration<double>(chrono::steady_clock::now()-t0).count(); };
    double t_prev = sec();

    // Filters / constants
    static double sx=0, sy=0, sz=0;                 // EMA of small-angle deltas (rad)
    const double dead = DEAD_DEG * M_PI/180.0;
    static const Mat Rm = R_mount();

    Mat frame, warped, stab;
    int v4lTimeouts = 0;
    const int MAX_V4L_TIMEOUTS = 5;

    while (true){
        app.processEvents(QEventLoop::AllEvents, 1);

        cap.grab();
        if (!cap.retrieve(frame) || frame.empty()) {
            if (++v4lTimeouts >= MAX_V4L_TIMEOUTS) { cerr << "V4L2: repeated empty retrieves\n"; break; }
            this_thread::sleep_for(chrono::milliseconds(2));
            continue;
        }
        v4lTimeouts = 0;

        const double t_now = sec();
        const double dt    = max(0.0, t_now - t_prev);
        t_prev = t_now;

        // ---- latest gyro ----
        GyroSample g;
        {
            lock_guard<mutex> lk(g_last_mtx);
            g = g_haveGyro ? g_lastGyro : GyroSample{t_now,0,0,0};
        }

        // Small rotation vector in BODY (rad) over video dt
        Vec3d r_body(g.wx*dt, g.wy*dt, g.wz*dt);

        // Map to CAMERA frame: r_cam = Rm * r_body
        Mat rM = Rm * (Mat_<double>(3,1) << r_body[0], r_body[1], r_body[2]);
        double rx = rM.at<double>(0), ry = rM.at<double>(1), rz = rM.at<double>(2);

        // Optionally kill yaw completely (compass-free)
        if (!USE_YAW) ry = 0.0;

        auto dz = [&](double& v){ if (fabs(v) < dead) v = 0.0; };
        dz(rx); dz(ry); dz(rz);

        // EMA on small-angle deltas
        sx = EMA_ALPHA*sx + (1.0-EMA_ALPHA)*rx;   // around X ~ pitch
        sy = EMA_ALPHA*sy + (1.0-EMA_ALPHA)*ry;   // around Y ~ yaw
        sz = EMA_ALPHA*sz + (1.0-EMA_ALPHA)*rz;   // around Z ~ roll

        // Gentle clamps
        auto clamp = [](double v, double a){ return std::max(-a, std::min(a, v)); };
        sx = clamp(sx,  8.0 * M_PI/180.0);
        sy = clamp(sy,  8.0 * M_PI/180.0);
        sz = clamp(sz,  4.0 * M_PI/180.0);

        // Map to pixels/angle (same mapping as before)
        const double dx = SIGN_DX  * GAIN_DX  * fx * ( sy );
        const double dy = SIGN_DY  * GAIN_DY  * fy * (-sx );
        const double th = SIGN_ROT * GAIN_ROT * ( sz ); // radians

        // Rotate around center, then translate
        const Point2f C(float(W*0.5), float(H*0.5));
        Mat A = getRotationMatrix2D(C, th * 180.0/M_PI, 1.0);
        A.at<double>(0,2) += dx;
        A.at<double>(1,2) += dy;

        warpAffine(frame, warped, A, Size(W,H), INTER_LINEAR, BORDER_CONSTANT, Scalar(0,0,0));

        // Auto-zoom (optional)
        Mat T;
        if (USE_AUTO_ZOOM){
            double margin = std::max(std::abs(dx)/W, std::abs(dy)/H) + 0.002;
            double zoom   = std::min(1.0, 1.0 - 1.5*margin);
            T = getRotationMatrix2D(Point2f(W*0.5f, H*0.5f), 0.0, zoom);
        } else {
            T = getRotationMatrix2D(Point2f(W*0.5f, H*0.5f), 0.0, ZOOM);
        }
        warpAffine(warped, stab, T, Size(W,H), INTER_LINEAR, BORDER_CONSTANT, Scalar(0,0,0));

        // Debug overlay
        rectangle(stab, Rect(20,20,W-40,H-40), Scalar(0,255,255), 2);
        line(stab, Point(W/2, 0),   Point(W/2, H), Scalar(255,255,255), 1);
        line(stab, Point(0,   H/2), Point(W,   H/2), Scalar(255,255,255), 1);

        char buf[320];
        snprintf(buf, sizeof(buf),
                 "dx=%.1f dy=%.1f th=%.2fdeg | r_cam[deg]=(%.2f,%.2f,%.2f) | dt=%.3f | yaw=%s",
                 dx, dy, th*180.0/M_PI,
                 sx*180.0/M_PI, sy*180.0/M_PI, sz*180.0/M_PI,
                 dt, USE_YAW ? "ON" : "OFF");
        putText(stab, buf, Point(20,40), FONT_HERSHEY_SIMPLEX, 0.6, Scalar(0,0,0), 3, LINE_AA);
        putText(stab, buf, Point(20,40), FONT_HERSHEY_SIMPLEX, 0.6, Scalar(0,255,0), 1, LINE_AA);

        writer.write(stab);
    }
    return 0;
}
