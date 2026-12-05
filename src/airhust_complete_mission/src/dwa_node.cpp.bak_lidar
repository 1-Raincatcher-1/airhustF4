#include <ros/ros.h>
#include <mavros_msgs/PositionTarget.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/State.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <mission_msgs/Gate.h>
#include <mission_vision/FindPad.h>
#include <std_srvs/Trigger.h>
#include <string>
#include <livox_ros_driver2/CustomMsg.h>

#include <cmath>
#include <vector>
#include <algorithm>

// ============================================================
//  第五关：起飞 -> DWA 避障 -> 穿两道门 -> 视觉区
//  坐标：odom（出生点原点）；点云是 world，减 SPAWN 转 odom
//  避障：速度控制 + DWA；穿门：位置控制 + 三条车道投票
// ============================================================

const double SPAWN_X = -9.5, SPAWN_Y = -4.0, SPAWN_Z = 0.10;
const double TARGET_Z = 1.2;
const double ERR_Z = 0.15;
const int    BINS = 360;

const double V_MAX = 0.6, V_MIN = 0.15;
const int    N_DIR = 16, N_SPD = 3;
const double T_PRED = 1.2, DT_PRED = 0.3;
const double SAFE_R = 0.40;
const double CLEAR_MAX = 2.0;
const double W_GOAL = 1.0, W_OBS = 2.0, W_SPEED = 0.5;

const double AVOID_GOAL_X = 7.0, AVOID_GOAL_Y = 3.55;   // 走最上方的空走廊，避开柱子
const double DOOR1_WAIT_X = 7.4;      // 第一道门前的等待 x
const double DOOR2_WAIT_X = 10.2;     // 第二道门前的等待 x
const double DOOR1_PASS_X = 10.2;     // 穿过第一道门后的 x
const double DOOR2_PASS_X = 12.7;     // 穿过第二道门后的 x
const double VISION_X = 13.6, VISION_Y = 0.0;

// ---------------- 视觉段参数（odom 坐标） ----------------
const double VQR_X = 13.0, VQR_Y = 0.0;      // 二维码位置
const double VPAD_X = 15.0;                   // 三个 pad 的 x
const double VPAD_YS[3] = {2.0, 0.0, -2.0};   // 三个 pad 的 y
const double VCRUISE_Z = 1.3;                 // 视觉段巡航高度
const double VCORRECT_ABOVE = 0.60;           // 高于此高度才做视觉修正
const double VCORRECT_MAX = 0.30;             // 每次修正限幅
const double VLAND_Z = 0.12;                  // 降到这个高度切 AUTO.LAND


const int MASK_VEL = 1 + 2 + 32 + 64 + 128 + 256 + 2048;   // 速度 xy + 位置 z
const int MASK_POS = 8 + 16 + 32 + 64 + 128 + 256 + 2048;  // 位置 xyz

mavros_msgs::State current_state;
double px = 0, py = 0, pz = 0, yaw_now = 0;
float  bins[BINS];

struct P3 { double x, y, z; };//结构体
std::vector<P3> pts_odom;//std::vector(动态数组)
ros::Time last_cloud_t;
int       cloud_pts = 0;

// ---- 同学的感知节点给的门洞信息（世界系）----
struct GateInfo
{
    bool      valid = false;
    double    x = 0, y = 0, w = 0;      // 世界系 x、缺口中心 y、缺口宽度
    ros::Time t;
};
GateInfo gate_fixed, gate_random;

void gate_fixed_cb(const mission_msgs::Gate::ConstPtr& m)
{
    if (!m->valid) return;
    gate_fixed.valid = true;
    gate_fixed.x = m->pose.pose.position.x;
    gate_fixed.y = m->pose.pose.position.y;
    gate_fixed.w = m->inner_size.y;
    gate_fixed.t = ros::Time::now();
}

void gate_random_cb(const mission_msgs::Gate::ConstPtr& m)
{
    if (!m->valid) return;
    gate_random.valid = true;
    gate_random.x = m->pose.pose.position.x;
    gate_random.y = m->pose.pose.position.y;
    gate_random.w = m->inner_size.y;
    gate_random.t = ros::Time::now();
}

bool gate_ok(const GateInfo& g)
{
    return g.valid && (ros::Time::now() - g.t).toSec() < 3.0;
}

void state_cb(const mavros_msgs::State::ConstPtr& msg) { current_state = *msg; }

//里程计回调：
void odom_cb(const nav_msgs::Odometry::ConstPtr& msg)
{
    px = msg->pose.pose.position.x;
    py = msg->pose.pose.position.y;
    pz = msg->pose.pose.position.z;
    double qx = msg->pose.pose.orientation.x, qy = msg->pose.pose.orientation.y;
    double qz = msg->pose.pose.orientation.z, qw = msg->pose.pose.orientation.w;
    yaw_now = std::atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz));
}

// 原始激光雷达：机体系 -> odom，绕开建图节点（它会把近处点滤掉）
void lidar_cb(const livox_ros_driver2::CustomMsg::ConstPtr& msg)
{
    for (int i = 0; i < BINS; i++) bins[i] = 100.0f;

    std::vector<P3> tmp;
    tmp.reserve(4000);

    const double cy = std::cos(yaw_now), sy = std::sin(yaw_now);

    for (uint32_t i = 0; i < msg->point_num; i++)
    {
        const livox_ros_driver2::CustomPoint& p = msg->points[i];
        if (std::fabs(p.z) > 0.70) continue;               // 同高一层
        double r = std::sqrt(p.x * p.x + p.y * p.y);
        if (r < 0.20 || r > 6.0) continue;

        double ox = px + cy * p.x - sy * p.y;              // 机体系 -> odom
        double oy = py + sy * p.x + cy * p.y;
        double oz = pz + p.z;

        double b = std::atan2(p.y, p.x);
        if (b < 0) b += 2 * M_PI;
        int k = (int)(b / (2 * M_PI) * BINS) % BINS;
        if (r < bins[k]) bins[k] = (float)r;

        tmp.push_back({ox, oy, oz});
    }
    pts_odom.swap(tmp);//把tmp里的数据倒进pts_odom
    last_cloud_t = ros::Time::now();
    cloud_pts    = (int)pts_odom.size();
}

// 备用：如果以后还想用建图结果
void cloud_cb(const sensor_msgs::PointCloud2::ConstPtr& msg)
{
    for (int i = 0; i < BINS; i++) bins[i] = 100.0f;

    std::vector<P3> tmp;
    tmp.reserve(3000);

    sensor_msgs::PointCloud2ConstIterator<float> ix(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iy(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iz(*msg, "z");

    for (; ix != ix.end(); ++ix, ++iy, ++iz)
    {
        double ox = *ix - SPAWN_X;//*iy,x是雷达的原始数据（world)得到odom坐标
        double oy = *iy - SPAWN_Y;
        double oz = *iz - SPAWN_Z;

        if (std::fabs(oz - pz) > 0.70) continue;

        double dx = ox - px, dy = oy - py;
        double r = std::sqrt(dx * dx + dy * dy);
        if (r < 0.20 || r > 6.0) continue;

        double b = std::atan2(dy, dx);
        if (b < 0) b += 2 * M_PI;
        int k = (int)(b / (2 * M_PI) * BINS) % BINS;
        if (r < bins[k]) bins[k] = (float)r;

        tmp.push_back({ox, oy, oz});
    }
    pts_odom.swap(tmp);
    last_cloud_t = ros::Time::now();
    cloud_pts    = (int)pts_odom.size();
} 

// ---------------- DWA ----------------
bool will_hit(double wx, double wy, double& clear)
{
    double dx = wx - px, dy = wy - py;
    double r = std::sqrt(dx * dx + dy * dy);
    double b = std::atan2(dy, dx);
    if (b < 0) b += 2 * M_PI;
    int bin = (int)(b / (2 * M_PI) * BINS) % BINS;

    double dmin = 100.0;
    for (int k = -2; k <= 2; k++)
    {
        int j = (bin + k + BINS) % BINS;
        if (bins[j] < dmin) dmin = bins[j];
    }
    if (dmin > 50.0) { clear = CLEAR_MAX; return false; }
    clear = dmin - r;
    if (clear > CLEAR_MAX) clear = CLEAR_MAX;
    return (r + SAFE_R > dmin);
}

void dwa_choose(double gx, double gy, double& out_vx, double& out_vy)
{
    double best = -1e9; out_vx = 0; out_vy = 0;
    for (int a = 0; a < N_DIR; a++)
    {
        double ang = a * 2 * M_PI / N_DIR;
        for (int s = 0; s < N_SPD; s++)
        {
            double sp = V_MIN + (V_MAX - V_MIN) * s / (N_SPD - 1);
            double vx = sp * std::cos(ang), vy = sp * std::sin(ang);
            bool hit = false;
            double min_clear = CLEAR_MAX;

            for (double t = DT_PRED; t <= T_PRED + 1e-6; t += DT_PRED)
            {
                double c;
                if (will_hit(px + vx * t, py + vy * t, c)) { hit = true; break; }
                if (c < min_clear) min_clear = c;
            }
            if (hit) continue;

            double d_goal = std::hypot(gx - (px + vx * T_PRED), gy - (py + vy * T_PRED));
            double score = -W_GOAL * d_goal + W_OBS * min_clear + W_SPEED * sp;
            if (score > best) { best = score; out_vx = vx; out_vy = vy; }
        }
    }
}

// ---------------- APF（人工势场）避障 ----------------
// 细柱（半径 0.1 m）：外圈 1.2 m、内圈 0.6 m
const double APF_R_OUT = 1.2, APF_R_IN = 0.6;
const double APF_P_R = 0.45, APF_P_R_IN = 1.5;
const double APF_V_MAX = 0.35, APF_P_XY = 0.8;

double dist_c = 100.0, ang_c = 0.0;

void apf_hist()
{
    dist_c = 100.0; ang_c = 0.0;
    for (int i = 0; i < BINS; i++)
        if (bins[i] < dist_c) { dist_c = bins[i]; ang_c = i * 2 * M_PI / BINS; }
}

void apf_choose(double gx, double gy, double& vx, double& vy)
{
    apf_hist();

    // 引力
    double tx = APF_P_XY * (gx - px);
    double ty = APF_P_XY * (gy - py);
    double tn = std::hypot(tx, ty);
    if (tn > APF_V_MAX) { tx = tx / tn * APF_V_MAX; ty = ty / tn * APF_V_MAX; }

    // 斥力（只考虑最近障碍，方向背离）
    double rx = 0, ry = 0;
    if (dist_c < APF_R_OUT)
    {
        double F = (dist_c > APF_R_IN)
                 ? APF_P_R * (APF_R_OUT - dist_c)
                 : APF_P_R * (APF_R_OUT - APF_R_IN) + APF_P_R_IN * (APF_R_IN - dist_c);
        if (F > APF_V_MAX) F = APF_V_MAX;
        // 障碍在 odom 系下的方向
        double ox = px + dist_c * std::cos(ang_c);
        double oy = py + dist_c * std::sin(ang_c);
        double ux = (px - ox), uy = (py - oy);
        double un = std::hypot(ux, uy);
        if (un > 1e-3) { rx = F * ux / un; ry = F * uy / un; }
    }

    vx = tx + rx; vy = ty + ry;
    double n = std::hypot(vx, vy);
    if (n > APF_V_MAX) { vx = vx / n * APF_V_MAX; vy = vy / n * APF_V_MAX; }
}
// 门只有三个可能的通道，中心 y = 1.5 / 2.5 / 3.5
// ---------------- A* 全局规划（静态柱子场最稳） ----------------
#include <queue>
#include <cstring>

const double RES = 0.10;         // 栅格 10 cm
const double GX0 = -1.0, GY0 = -5.0;
const int    GNX = 100, GNY = 105;   // x: -1.0~9.0, y: -5.0~5.5
const double INFLATE = 0.30;     // 障碍膨胀半径（机身半宽 + 余量）

static bool  occ[GNX][GNY];
static float gsc[GNX][GNY];

inline bool in_grid(int i, int j) { return i >= 0 && i < GNX && j >= 0 && j < GNY; }
inline int  gi(double x) { return (int)std::lround((x - GX0) / RES); }
inline int  gj(double y) { return (int)std::lround((y - GY0) / RES); }
inline double gx_of(int i) { return GX0 + i * RES; }
inline double gy_of(int j) { return GY0 + j * RES; }

void build_grid()
{
    for (int i = 0; i < GNX; i++)
        for (int j = 0; j < GNY; j++) occ[i][j] = false;

    for (size_t k = 0; k < pts_odom.size(); k++)
    {
        const P3& p = pts_odom[k];//从存放所有障碍物点的容器 pts_odom 中，取出第 k 个点，并把它命名为 p，方便后面使用（&取地址，p相当于是别名）
        int i = gi(p.x), j = gj(p.y);
        if (in_grid(i, j)) occ[i][j] = true;//把网格标记为障碍物
    }
    int R = (int)(INFLATE / RES);
    static bool tmp[GNX][GNY];
    memcpy(tmp, occ, sizeof(occ));
    for (int i = 0; i < GNX; i++)
        for (int j = 0; j < GNY; j++)
            if (tmp[i][j])
                for (int di = -R; di <= R; di++)
                    for (int dj = -R; dj <= R; dj++)
                    {
                        int a = i + di, b = j + dj;
                        if (in_grid(a, b) && di * di + dj * dj <= R * R) occ[a][b] = true;
                    }
}

struct NodeQ { float f; int i, j; };
struct CmpQ { bool operator()(const NodeQ& a, const NodeQ& b) const { return a.f > b.f; } };

bool astar_next(double sx, double sy, double gx, double gy, double& wx, double& wy)
{
    int si = gi(sx), sj = gj(sy), ti = gi(gx), tj = gj(gy);
    if (!in_grid(si, sj) || !in_grid(ti, tj)) return false;

    auto relax = [&](int& i, int& j) {
        if (!occ[i][j]) return;
        for (int r = 1; r <= 6; r++)
            for (int di = -r; di <= r; di++)
                for (int dj = -r; dj <= r; dj++)
                {
                    int a = i + di, b = j + dj;
                    if (in_grid(a, b) && !occ[a][b]) { i = a; j = b; return; }
                }
    };
    relax(si, sj); relax(ti, tj);

    for (int i = 0; i < GNX; i++)
        for (int j = 0; j < GNY; j++) gsc[i][j] = 1e9f;

    static int par_i[GNX][GNY], par_j[GNX][GNY];
    std::priority_queue<NodeQ, std::vector<NodeQ>, CmpQ> open;

    gsc[si][sj] = 0;
    par_i[si][sj] = si; par_j[si][sj] = sj;
    open.push({(float)std::hypot(ti - si, tj - sj), si, sj});

    const int di8[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    const int dj8[8] = {0, 0, 1, -1, 1, -1, 1, -1};

    while (!open.empty())
    {
        NodeQ n = open.top(); open.pop();
        if (n.i == ti && n.j == tj) break;
        for (int d = 0; d < 8; d++)
        {
            int a = n.i + di8[d], b = n.j + dj8[d];
            if (!in_grid(a, b) || occ[a][b]) continue;
            float step = (d < 4) ? 1.0f : 1.4142f;
            float ng = gsc[n.i][n.j] + step;
            if (ng < gsc[a][b])
            {
                gsc[a][b] = ng;
                par_i[a][b] = n.i; par_j[a][b] = n.j;
                open.push({ng + (float)std::hypot(ti - a, tj - b), a, b});
            }
        }
    }
    if (gsc[ti][tj] >= 1e8f) return false;

    std::vector<std::pair<int,int> > path;
    int i = ti, j = tj;
    while (!(i == si && j == sj))
    {
        path.push_back(std::make_pair(i, j));
        int pi = par_i[i][j], pj = par_j[i][j];
        if (pi == i && pj == j) break;
        i = pi; j = pj;
    }
    if (path.empty()) { wx = gx; wy = gy; return true; }

    std::reverse(path.begin(), path.end());
    for (size_t k = 0; k < path.size(); k++)
    {
        double dx = gx_of(path[k].first) - sx, dy = gy_of(path[k].second) - sy;
        if (std::hypot(dx, dy) > 0.7)
        { wx = gx_of(path[k].first); wy = gy_of(path[k].second); return true; }
    }
    wx = gx_of(path.back().first); wy = gy_of(path.back().second);
    return true;
}

// 统计每条车道（前方 3 米、y±0.45、|z-pz|<0.8）里的点数，最少的那个就是洞
bool choose_lane(double& lane_out, int& best_cnt_out, int& total_out)
{
    const double lane_y[3] = {1.5, 2.5, 3.5};
    int cnt[3] = {0, 0, 0};

    for (size_t i = 0; i < pts_odom.size(); i++)
    {
        const P3& p = pts_odom[i];
        if (p.x < px + 0.40 || p.x > px + 3.20) continue;     // 前方 0.4~3.2 米
        if (std::fabs(p.z - pz) > 0.80) continue;

        // 窗口要窄：场地里有隔墙在 y=1.0，太宽会把墙算进车道
        for (int s = 0; s < 3; s++)
            if (std::fabs(p.y - lane_y[s]) < 0.28) cnt[s]++;
    }

    total_out = cnt[0] + cnt[1] + cnt[2];

    // 调试：三条车道各多少点，窗户里点的平均 x
    double sumx = 0; int nn = 0;
    for (size_t i = 0; i < pts_odom.size(); i++)
    {
        const P3& q = pts_odom[i];
        if (q.x > px + 0.40 && q.x < px + 3.20 && std::fabs(q.z - pz) < 0.80) { sumx += q.x; nn++; }
    }
    ROS_INFO("LANE dbg: c[1.5]=%d c[2.5]=%d c[3.5]=%d tot=%d wallx=%.2f n=%d px=%.2f py=%.2f",
             cnt[0], cnt[1], cnt[2], total_out, nn ? sumx / nn : -1.0, nn, px, py);

    if (total_out < 30) return false;        // 点太少，不可信，别乱选

    int best = 0;
    for (int s = 1; s < 3; s++) if (cnt[s] < cnt[best]) best = s;
    lane_out     = lane_y[best];
    best_cnt_out = cnt[best];

    // 硬性要求：这条车道必须"基本是空的"
    if ((double)cnt[best] > 0.35 * total_out) return false;
    if (cnt[best] > 150) return false;

    // ---- 精修：在选中车道附近用 5cm 分辨率量出真正的空档，取中点 ----
    const double FY0 = 0.30, FY1 = 4.60, FB = 0.05;
    const int FN = (int)((FY1 - FY0) / FB);
    bool focc[FN];
    for (int i = 0; i < FN; i++) focc[i] = false;
    for (size_t i = 0; i < pts_odom.size(); i++)
    {
        const P3& q = pts_odom[i];
        if (q.x < px + 0.40 || q.x > px + 3.20) continue;
        if (std::fabs(q.z - pz) > 0.80) continue;
        int k = (int)((q.y - FY0) / FB);
        if (k >= 0 && k < FN) focc[k] = true;
    }
    int c0 = (int)((lane_out - FY0) / FB);          // 从车道中心往两边扩
    int lo = c0, hi = c0;
    while (lo > 0 && !focc[lo - 1]) lo--;
    while (hi < FN - 1 && !focc[hi + 1]) hi++;
    double refined = FY0 + 0.5 * (lo + hi + 1) * FB;  // 空档中点
    if (refined > FY0 && refined < FY1) lane_out = refined;

    ROS_INFO("LANE refined: %.2f -> %.2f (free run %d..%d)", lane_y[best], lane_out, lo, hi);
    return true;
}

// /perception/obstacles 的回调：原版只订阅、未使用数据，这里保持订阅但不处理
int main(int argc, char** argv)
{
    ros::init(argc, argv, "dwa_node");
    ros::NodeHandle nh;

    // 障碍物话题：回调未实现、主控也未使用其数据，订阅已去掉
    // /perception/debug/cloud 与 /livox/lidar 重复写 bins，只保留 lidar_cb
    ros::Subscriber state_sub = nh.subscribe("/mavros/state", 10, state_cb);
    ros::Subscriber odom_sub  = nh.subscribe("/mavros/local_position/odom", 10, odom_cb);
    ros::Subscriber lidar_sub = nh.subscribe("/livox/lidar", 1, lidar_cb);
    ros::Subscriber gfix_sub  = nh.subscribe("/perception/gate_fixed", 1, gate_fixed_cb);
    ros::Subscriber grand_sub = nh.subscribe("/perception/gate_random", 1, gate_random_cb);

    ros::Publisher sp_pub = nh.advertise<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 10);
    ros::ServiceClient set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("/mavros/set_mode");
    ros::ServiceClient arm_client = nh.serviceClient<mavros_msgs::CommandBool>("/mavros/cmd/arming");

    ROS_INFO("等待视觉服务 ...");
    ros::service::waitForService("/vision/decode_qr", ros::Duration(30.0));
    ros::service::waitForService("/vision/find_pad", ros::Duration(30.0));
    ros::ServiceClient qr_client  = nh.serviceClient<std_srvs::Trigger>("/vision/decode_qr");
    ros::ServiceClient pad_client = nh.serviceClient<mission_vision::FindPad>("/vision/find_pad");

    ros::Rate rate(20);
    int phase = 0;
    ros::Time last_req = ros::Time::now(), phase_t0 = ros::Time::now(), t_print = ros::Time::now();

    double lane1 = 2.5, lane2 = 2.5;
    int    scan_try = 0;
    double scan_x = 0.0;
    bool crashed = false;
    std::string vlabel;                            // 二维码解出的标签
    int    vpad_i = 0;                             // 当前试第几个 pad
    double vpad_x = VISION_X, vpad_y = VISION_Y;   // 目标 pad 坐标
    double vdescend_z = TARGET_Z;                  // 降落目标高度
    int    vqr_try = 0;                            // 解码重试次数
    ros::Time vlast_qr = ros::Time::now();

    while (ros::ok())
    {
        mavros_msgs::PositionTarget sp;
        sp.coordinate_frame = 1;
        sp.type_mask = MASK_POS;
        sp.position.x = px;         // 默认原地保持
        sp.position.y = py;
        sp.position.z = TARGET_Z;
        sp.yaw = 0.0;

        if (phase == 0)
        {
            if (current_state.mode != "OFFBOARD" && (ros::Time::now() - last_req > ros::Duration(3.0)))
            {
                mavros_msgs::SetMode srv; srv.request.custom_mode = "OFFBOARD";
                if (set_mode_client.call(srv) && srv.response.mode_sent) ROS_INFO("OFFBOARD requested");
                last_req = ros::Time::now();
            }
            else if (current_state.mode == "OFFBOARD" && !current_state.armed &&
                     (ros::Time::now() - last_req > ros::Duration(3.0)))
            {
                mavros_msgs::CommandBool srv; srv.request.value = true;
                if (arm_client.call(srv) && srv.response.success) ROS_INFO("Armed");
                last_req = ros::Time::now();
            }
            else if (current_state.armed) { ROS_INFO("PHASE 1 TAKEOFF"); phase = 1; phase_t0 = ros::Time::now(); }
        }
        else if (phase == 1)
        {
            if (std::fabs(pz - TARGET_Z) < ERR_Z) { ROS_INFO("PHASE 2 AVOID"); phase = 2; phase_t0 = ros::Time::now(); }
        }
        else if (phase == 2)          // 避障（A* 规划 + 速度跟随）
        {
            static ros::Time plan_t = ros::Time(0);
            static double wpt_x = AVOID_GOAL_X, wpt_y = AVOID_GOAL_Y;

            // 起步阶段先横着挪到走廊高度，别贴着柱子和西墙走
            double goal_x = AVOID_GOAL_X, goal_y = AVOID_GOAL_Y;
            if (px < 1.20) { goal_x = 1.20; goal_y = 3.55; }

            if (plan_t.isZero() || (ros::Time::now() - plan_t).toSec() > 1.0)
            {
                plan_t = ros::Time::now();
                // 点云还没攒够就先别动，站着等
                if (cloud_pts > 300)
                {
                    build_grid();
                    double tx, ty;
                    if (astar_next(px, py, goal_x, goal_y, tx, ty)) { wpt_x = tx; wpt_y = ty; }
                    else { wpt_x = goal_x; wpt_y = goal_y; }
                }
                else
                {
                    wpt_x = px; wpt_y = py;
                }
            }

            // 只在正前方很近时减速停下（不做横向推，避免被推进柱子区）
            {
                float dfront = 100.0f;
                for (int i = -25; i <= 25; i++)
                {
                    int k = (i + BINS) % BINS;
                    if (bins[k] < dfront) dfront = bins[k];
                }
                if (dfront < 0.45f)
                {
                    wpt_x = px; wpt_y = py;      // 原地停一下，等云更新
                    ROS_WARN_THROTTLE(1.0, "FRONT %.2f m, hold", dfront);
                }
            }

            // 航点限幅：不许贴顶墙（内壁 y=4.0），也不许掉进柱子区
            if (wpt_y > 3.72) wpt_y = 3.72;
            if (wpt_y < 3.20) wpt_y = 3.20;   // 柱子最高到 3.10，绝对不许低于这条线

            // 用位置控制给航点：PX4 自己保证高度和平滑
            sp.type_mask = MASK_POS;
            sp.position.x = wpt_x;
            sp.position.y = wpt_y;
            sp.position.z = TARGET_Z;

            // 卡住检测：位置 1.5 秒没变就临时换个航点方向
            static double last_x = 0, last_y = 0;
            static ros::Time stuck_t = ros::Time(0);
            if (std::hypot(px - last_x, py - last_y) > 0.10) { last_x = px; last_y = py; stuck_t = ros::Time::now(); }
            else if (!stuck_t.isZero() && (ros::Time::now() - stuck_t).toSec() > 2.0)
            {
                wpt_x = px + 0.6; wpt_y = py + 0.5;      // 侧向挪一下再规划
                stuck_t = ros::Time::now();
            }

            if (std::hypot(AVOID_GOAL_X - px, AVOID_GOAL_Y - py) < 0.60)
            { ROS_INFO("PHASE 3 DOOR1_WAIT (x=%.2f)", px); phase = 3; phase_t0 = ros::Time::now(); }
            else if ((ros::Time::now() - phase_t0).toSec() > 90.0)
            { ROS_WARN("avoid timeout"); phase = 3; phase_t0 = ros::Time::now(); }
        }
        else if (phase == 3)          // 到第一道门前
        {
            sp.position.x = DOOR1_WAIT_X; sp.position.y = 2.5;
            if (std::hypot(DOOR1_WAIT_X - px, 2.5 - py) < 0.25 || (ros::Time::now() - phase_t0).toSec() > 30.0)
            { ROS_INFO("PHASE 4 DOOR1_SCAN (pos=%.2f,%.2f)", px, py); phase = 4; phase_t0 = ros::Time::now(); }
        }
        else if (phase == 4)          // 停住，等点云再投票（不敢盲选）
        {
            sp.position.x = px; sp.position.y = py;
            double el = (ros::Time::now() - phase_t0).toSec();
            bool cloud_fresh = !last_cloud_t.isZero() && (ros::Time::now() - last_cloud_t).toSec() < 0.6;

            if (el > 1.0)
            {
                static ros::Time dbg_t = ros::Time(0);
                if ((ros::Time::now() - dbg_t).toSec() > 1.0)
                {
                    dbg_t = ros::Time::now();
                    int win = 0;
                    for (size_t i = 0; i < pts_odom.size(); i++)
                    {
                        const P3& q = pts_odom[i];
                        if (q.x > px + 0.40 && q.x < px + 3.20 && std::fabs(q.z - pz) < 0.80) win++;
                    }
                    ROS_INFO("scan: cloud=%d win=%d age=%.1fs", cloud_pts, win,
                             last_cloud_t.isZero() ? -1.0 : (ros::Time::now() - last_cloud_t).toSec());
                }
            }
            if (el > 1.0 && gate_ok(gate_random))
            {
                lane1 = gate_random.y + 4.0;             // 世界 y -> odom y
                ROS_INFO("DOOR1 perception: world_x=%.2f gap_y(odom)=%.2f width=%.2f",
                         gate_random.x, lane1, gate_random.w);
                ROS_INFO("PHASE 5 DOOR1_ALIGN");
                phase = 5; phase_t0 = ros::Time::now();
            }
            else if (el > 1.0 && cloud_fresh)
            {
                double lane; int c, tot;
                if (choose_lane(lane, c, tot))
                {
                    lane1 = lane;
                    ROS_INFO("DOOR1 lane=%.1f (best=%d of %d pts)", lane1, c, tot);
                    ROS_INFO("PHASE 5 DOOR1_ALIGN");
                    phase = 5; phase_t0 = ros::Time::now();
                }
                else if (el > 3.0 && scan_try < 4)
                {
                    scan_try++;
                    scan_x = px - 0.50;
                    ROS_WARN("DOOR1 only %d pts, back off #%d", tot, scan_try);
                    phase = 41; phase_t0 = ros::Time::now();
                }
                else if (el > 14.0)
                {
                    lane1 = 2.5;
                    ROS_WARN("DOOR1 no cloud, default lane 2.5");
                    phase = 5; phase_t0 = ros::Time::now();
                }
            }
        }
        else if (phase == 41)         // 往后退 0.5 米再看（贴太近雷达看不见）
        {
            sp.position.x = scan_x; sp.position.y = py;
            if (std::fabs(scan_x - px) < 0.12 || (ros::Time::now() - phase_t0).toSec() > 4.0)
            { phase = 4; phase_t0 = ros::Time::now(); }
        }
        else if (phase == 5)          // 对准车道 y
        {
            sp.position.x = DOOR1_WAIT_X; sp.position.y = lane1;
            static ros::Time ok1_t = ros::Time(0);
            if (std::fabs(lane1 - py) < 0.06)
            {
                if (ok1_t.isZero()) ok1_t = ros::Time::now();
                else if ((ros::Time::now() - ok1_t).toSec() > 0.5)
                { ROS_INFO("PHASE 6 DOOR1_CROSS (pos=%.2f,%.2f lane=%.2f)", px, py, lane1); phase = 6; phase_t0 = ros::Time::now(); ok1_t = ros::Time(0); }
            }
            else ok1_t = ros::Time(0);
            if ((ros::Time::now() - phase_t0).toSec() > 25.0)
            { ROS_WARN("DOOR1 align timeout, cross anyway"); phase = 6; phase_t0 = ros::Time::now(); }
        }
        else if (phase == 6)          // 直线穿过第一道门
        {
            sp.position.x = DOOR1_PASS_X; sp.position.y = lane1;
            if (px > DOOR1_PASS_X - 0.40 || (ros::Time::now() - phase_t0).toSec() > 30.0)
            { ROS_INFO("PHASE 7 DOOR2_SCAN (x=%.2f)", px); phase = 7; phase_t0 = ros::Time::now(); }
        }
        else if (phase == 7)          // 第二道门前：到位后单独去扫描
        {
            sp.position.x = DOOR2_WAIT_X; sp.position.y = 2.5;
            if ((std::hypot(DOOR2_WAIT_X - px, 2.5 - py) < 0.25 && (ros::Time::now() - phase_t0).toSec() > 1.5)
                || (ros::Time::now() - phase_t0).toSec() > 30.0)
            { ROS_INFO("PHASE 8 DOOR2_SCAN (pos=%.2f,%.2f)", px, py); phase = 8; phase_t0 = ros::Time::now(); scan_try = 0; }
        }
        else if (phase == 8)          // 停住等点云
        {
            sp.position.x = px; sp.position.y = py;
            double el = (ros::Time::now() - phase_t0).toSec();
            bool cloud_fresh = !last_cloud_t.isZero() && (ros::Time::now() - last_cloud_t).toSec() < 0.6;

            if (el > 1.0)
            {
                static ros::Time dbg_t = ros::Time(0);
                if ((ros::Time::now() - dbg_t).toSec() > 1.0)
                {
                    dbg_t = ros::Time::now();
                    int win = 0;
                    for (size_t i = 0; i < pts_odom.size(); i++)
                    {
                        const P3& q = pts_odom[i];
                        if (q.x > px + 0.40 && q.x < px + 3.20 && std::fabs(q.z - pz) < 0.80) win++;
                    }
                    ROS_INFO("scan: cloud=%d win=%d age=%.1fs", cloud_pts, win,
                             last_cloud_t.isZero() ? -1.0 : (ros::Time::now() - last_cloud_t).toSec());
                }
            }
            if (el > 1.0 && gate_ok(gate_fixed))
            {
                lane2 = gate_fixed.y + 4.0;
                ROS_INFO("DOOR2 perception: world_x=%.2f gap_y(odom)=%.2f width=%.2f",
                         gate_fixed.x, lane2, gate_fixed.w);
                ROS_INFO("PHASE 9 DOOR2_ALIGN");
                phase = 9; phase_t0 = ros::Time::now();
            }
            else if (el > 1.0 && cloud_fresh)
            {
                double lane; int c, tot;
                if (choose_lane(lane, c, tot))
                {
                    lane2 = lane;
                    ROS_INFO("DOOR2 lane=%.1f (best=%d of %d pts)", lane2, c, tot);
                    ROS_INFO("PHASE 9 DOOR2_ALIGN");
                    phase = 9; phase_t0 = ros::Time::now();
                }
                else if (el > 3.0 && scan_try < 4)
                {
                    scan_try++;
                    scan_x = px - 0.50;
                    ROS_WARN("DOOR2 only %d pts, back off #%d", tot, scan_try);
                    phase = 81; phase_t0 = ros::Time::now();
                }
                else if (el > 14.0)
                {
                    lane2 = 2.5;
                    ROS_WARN("DOOR2 no cloud, default lane 2.5");
                    phase = 9; phase_t0 = ros::Time::now();
                }
            }
        }
        else if (phase == 81)         // 往后退一点
        {
            sp.position.x = scan_x; sp.position.y = py;
            if (std::fabs(scan_x - px) < 0.12 || (ros::Time::now() - phase_t0).toSec() > 4.0)
            { phase = 8; phase_t0 = ros::Time::now(); }
        }
        else if (phase == 9)          // 对准第二道门车道
        {
            sp.position.x = DOOR2_WAIT_X; sp.position.y = lane2;
            static ros::Time ok2_t = ros::Time(0);
            if (std::fabs(lane2 - py) < 0.06)
            {
                if (ok2_t.isZero()) ok2_t = ros::Time::now();
                else if ((ros::Time::now() - ok2_t).toSec() > 0.5)
                { ROS_INFO("PHASE 10 DOOR2_CROSS (pos=%.2f,%.2f lane=%.2f)", px, py, lane2); phase = 10; phase_t0 = ros::Time::now(); ok2_t = ros::Time(0); }
            }
            else ok2_t = ros::Time(0);
            if ((ros::Time::now() - phase_t0).toSec() > 25.0)
            { ROS_WARN("DOOR2 align timeout, cross anyway"); phase = 10; phase_t0 = ros::Time::now(); }
        }
        else if (phase == 10)         // 穿过第二道门
        {
            sp.position.x = DOOR2_PASS_X; sp.position.y = lane2;
            if (px > DOOR2_PASS_X - 0.40 || (ros::Time::now() - phase_t0).toSec() > 30.0)
            { ROS_INFO("PHASE 11 VISION (x=%.2f)", px); phase = 11; phase_t0 = ros::Time::now(); }
        }
        else if (phase == 11)         // 到视觉区
        {
            sp.position.x = VISION_X; sp.position.y = VISION_Y;
            if (std::hypot(VISION_X - px, VISION_Y - py) < 0.50 || (ros::Time::now() - phase_t0).toSec() > 30.0)
            { ROS_INFO("PHASE 12 DONE pos=(%.2f,%.2f) hand over to vision", px, py); phase = 12; }
        }
        else if (phase == 12)         // 飞到二维码上方
        {
            sp.position.x = VQR_X; sp.position.y = VQR_Y; sp.position.z = VCRUISE_Z;
            if ((std::hypot(VQR_X - px, VQR_Y - py) < 0.30 && std::fabs(pz - VCRUISE_Z) < 0.35)
                || (ros::Time::now() - phase_t0).toSec() > 40.0)
            { ROS_INFO("PHASE 13 QR_DECODE pos=(%.2f,%.2f,%.2f)", px, py, pz);
              phase = 13; phase_t0 = ros::Time::now(); vqr_try = 0; }
        }
        else if (phase == 13)         // 稳 2 秒后反复解码
        {
            sp.position.x = VQR_X; sp.position.y = VQR_Y; sp.position.z = VCRUISE_Z;
            if ((ros::Time::now() - phase_t0).toSec() > 2.0)
            {
                if (vlabel.empty() && (ros::Time::now() - vlast_qr).toSec() > 0.5)
                {
                    vlast_qr = ros::Time::now();
                    std_srvs::Trigger srv;
                    if (qr_client.call(srv) && srv.response.success && !srv.response.message.empty())
                    { vlabel = srv.response.message; ROS_INFO("QR => %s", vlabel.c_str()); }
                    else { vqr_try++; ROS_WARN("QR 解码失败，第 %d 次", vqr_try); }
                    if (vqr_try > 20) { vlabel = "doubao"; ROS_WARN("QR 超时，兜底 doubao"); }
                }
                if (!vlabel.empty()) { vpad_i = 0; phase = 14; phase_t0 = ros::Time::now(); }
            }
        }
        else if (phase == 14)         // 飞到一个候选 pad 上方
        {
            if (vpad_i >= 3)
            { ROS_WARN("三个 pad 都没找到 %s，直接降落", vlabel.c_str());
              phase = 18; phase_t0 = ros::Time::now(); }
            else
            {
                sp.position.x = VPAD_X; sp.position.y = VPAD_YS[vpad_i]; sp.position.z = VCRUISE_Z;
                if ((std::hypot(VPAD_X - px, VPAD_YS[vpad_i] - py) < 0.30 && std::fabs(pz - VCRUISE_Z) < 0.35)
                    || (ros::Time::now() - phase_t0).toSec() > 30.0)
                { phase = 15; phase_t0 = ros::Time::now(); }
            }
        }
        else if (phase == 15)         // 停稳后检测是不是目标
        {
            sp.position.x = VPAD_X; sp.position.y = VPAD_YS[vpad_i]; sp.position.z = VCRUISE_Z;
            if ((ros::Time::now() - phase_t0).toSec() > 1.5)
            {
                mission_vision::FindPad req;
                req.request.label = vlabel;
                if (pad_client.call(req) && req.response.found && req.response.confidence >= 0.40)
                {
                    vpad_x = req.response.x; vpad_y = req.response.y;
                    ROS_INFO("FOUND %s at (%.2f,%.2f) conf=%.2f", vlabel.c_str(),
                             vpad_x, vpad_y, req.response.confidence);
                    phase = 16; phase_t0 = ros::Time::now();
                }
                else
                { ROS_WARN("pad#%d 不是 %s，换下一个", vpad_i, vlabel.c_str());
                  vpad_i++; phase = 14; phase_t0 = ros::Time::now(); }
            }
        }
        else if (phase == 16)         // 稳住 1.5 秒
        {
            sp.position.x = vpad_x; sp.position.y = vpad_y; sp.position.z = VCRUISE_Z;
            if ((ros::Time::now() - phase_t0).toSec() > 1.5)
            { vdescend_z = VCRUISE_Z; phase = 17; phase_t0 = ros::Time::now(); }
        }
        else if (phase == 17)         // 降落：0.6 m 以下冻结水平位置
        {
            if ((ros::Time::now() - phase_t0).toSec() > 1.0)
            {
                phase_t0 = ros::Time::now();
                if (pz > VCORRECT_ABOVE)
                {
                    mission_vision::FindPad req;
                    req.request.label = vlabel;
                    if (pad_client.call(req) && req.response.found && req.response.confidence >= 0.50)
                    {
                        double dx = req.response.x - vpad_x;
                        double dy = req.response.y - vpad_y;
                        if (dx >  VCORRECT_MAX) dx =  VCORRECT_MAX;
                        if (dx < -VCORRECT_MAX) dx = -VCORRECT_MAX;
                        if (dy >  VCORRECT_MAX) dy =  VCORRECT_MAX;
                        if (dy < -VCORRECT_MAX) dy = -VCORRECT_MAX;
                        vpad_x += 0.6 * dx; vpad_y += 0.6 * dy;
                    }
                }
                double vstep = (pz > VCORRECT_ABOVE) ? 0.15 : 0.075;
                vdescend_z = pz - vstep;
                if (vdescend_z < VLAND_Z) vdescend_z = VLAND_Z;
                ROS_INFO("DESCEND z=%.2f -> (%.2f,%.2f)", pz, vpad_x, vpad_y);
                if (vdescend_z <= VLAND_Z + 0.01) { phase = 18; phase_t0 = ros::Time::now(); }
            }
            sp.position.x = vpad_x; sp.position.y = vpad_y; sp.position.z = vdescend_z;
        }
        else if (phase == 18)         // AUTO.LAND
        {
            sp.position.x = vpad_x; sp.position.y = vpad_y; sp.position.z = VLAND_Z;
            if (current_state.mode != "AUTO.LAND" &&
                (ros::Time::now() - last_req > ros::Duration(2.0)))
            {
                mavros_msgs::SetMode srv; srv.request.custom_mode = "AUTO.LAND";
                if (set_mode_client.call(srv)) ROS_INFO("请求 AUTO.LAND");
                last_req = ros::Time::now();
            }
            if (!current_state.armed)
            { ROS_INFO("PHASE 19 DONE 降落完成"); phase = 19; phase_t0 = ros::Time::now(); }
            else if ((ros::Time::now() - phase_t0).toSec() > 40.0)
            { ROS_WARN("落地超时"); phase = 19; phase_t0 = ros::Time::now(); }
        }
        else if (phase == 19)         // 完成
        {
            sp.position.x = vpad_x; sp.position.y = vpad_y; sp.position.z = 0.10;
            ROS_INFO_THROTTLE(5.0, "任务结束：label=%s pad=(%.2f,%.2f)",
                              vlabel.c_str(), vpad_x, vpad_y);
        }
        else
        {
            sp.position.x = VISION_X; sp.position.y = VISION_Y;
        }

        if (!crashed && phase > 1 && phase < 12 && pz < 0.50)
        {
            ROS_ERROR("CRASHED: z=%.2f at (%.2f,%.2f)", pz, px, py);
            crashed = true;
        }

        if ((ros::Time::now() - t_print).toSec() > 0.5)
        {
            t_print = ros::Time::now();
            float dmin = 100.0f; int bmin = -1;
            for (int i = 0; i < BINS; i++) if (bins[i] < dmin) { dmin = bins[i]; bmin = i; }
            ROS_INFO("phase=%d pos=(%.2f,%.2f,%.2f) lane1=%.1f lane2=%.1f near=%.2f@%d",
                     phase, px, py, pz, lane1, lane2, dmin, bmin);
            if (dmin < 0.40f) ROS_WARN("NEAR HIT %.2f m at %.1f deg (phase %d)", dmin,
                                       bmin * 360.0 / BINS, phase);
        }

        sp_pub.publish(sp);
        ros::spinOnce();
        rate.sleep();
    }
    return 0;
}

