/* Tự động sinh bởi tools/planner/plan.py (export_c.py) - KHÔNG SỬA TAY. */
#ifndef NAV_PARAMS_H
#define NAV_PARAMS_H

/* Đơn vị: mm, rad, m/s, s (trừ khi ghi khác). Nguồn: tools/planner/config.json. */

/* ---- xe (gốc tại tâm trục bánh, x hướng mũi xe) ---- */
#define NAV_CAR_FRONT              89.9f
#define NAV_CAR_REAR               47.6f
#define NAV_CAR_HW                 43.5f /* nửa bề rộng */
#define NAV_TRACK                  68.0f
#define NAV_WHEEL_W                18.0f
#define NAV_WHEEL_D                43.0f

/* ---- ToF: vị trí so với tâm trục bánh, góc so với mũi xe (dương = trái) ---- */
#define NAV_TOF_N                  5
#define NAV_TOF_MOUNT { {55.0f, 40.0f, 1.5708f}, {80.0f, 24.0f, 0.785398f}, {88.0f, 0.0f, 0.0f}, {80.0f, -24.0f, -0.785398f}, {55.0f, -40.0f, -1.5708f} }
#define NAV_TOF_FOV                0.436332f
#define NAV_TOF_MAX_MM             1200.0f
#define NAV_TOF_SIGMA_REL          0.02f /* nhiễu tỉ lệ (dùng làm R của EKF) */
#define NAV_TOF_SIGMA_MM           3.0f

/* ---- bám quỹ đạo (Kanayama): w = v*k + v*(k_y*e_y + k_th*sin(e_th)), e_y tính bằng m ---- */
#define NAV_K_Y                    300.0f
#define NAV_K_TH                   30.0f
#define NAV_K_X                    1.0f
#define NAV_V_MIN                  0.06f
#define NAV_LOOKAHEAD_MM           20.0f
#define NAV_STOP_FRONT_MM          70.0f /* phanh khẩn cấp khi M0 nhỏ hơn */

/* ---- EKF ---- */
#define NAV_EKF_ENABLE             1
#define NAV_Q_DIST_REL             0.03f
#define NAV_Q_GYRO                 0.00523599f /* rad/s */
#define NAV_Q_GYRO_SCALE           0.015f
#define NAV_GATE_CHI2              9.0f
#define NAV_EKF_MAX_RANGE          1000.0f
#define NAV_EKF_MAX_INC            0.698132f
#define NAV_P0_XY                  5.0f /* độ lệch chuẩn vị trí lúc đặt xe */
#define NAV_P0_TH                  0.0261799f

/* ---- phát hiện box lạ ---- */
#define NAV_DET_HIT                3
#define NAV_DET_DECAY_S            1.0f
#define NAV_DET_MAX_RANGE          600.0f
#define NAV_DET_REPLAN_SHIFT       25.0f
#define NAV_DET_MAX_SPREAD         30.0f
#define NAV_DET_LOCK_READS         12
#define NAV_DET_INFLATE_K          60.0f
#define NAV_DET_INFLATE_MAX        50.0f
#define NAV_DET_SPLIT_BACK         350.0f
#define NAV_DET_JOIN_AHEAD         150.0f
#define NAV_DET_H_WEIGHT           1.3f

/* ---- khoảng cách an toàn ---- */
#define NAV_BOX_HARD               25.0f
#define NAV_BOX_SOFT               50.0f
#define NAV_WALL_HARD              0.0f
#define NAV_WALL_SOFT              40.0f

/* ---- Hybrid A* (trên xe dùng lưới thô của quỹ đạo cứu cho cả nhánh né) ---- */
#define NAV_R_MIN                  150.0f
#define NAV_A_XY_RES               40.0f
#define NAV_A_TH_BINS              36
#define NAV_A_STEP                 60.0f
#define NAV_A_SUBSTEPS             4
#define NAV_A_W_CURV               0.15f
#define NAV_A_W_DCURV              0.6f
#define NAV_A_W_SOFT               4.0f

/* ---- quỹ đạo cứu: lùi + xoay tại chỗ ---- */
#define NAV_RCV_ENABLE             1
#define NAV_RCV_W_REV              2.0f
#define NAV_RCV_W_SWITCH           150.0f
#define NAV_RCV_W_SPIN             80.0f /* mm/rad */
#define NAV_RCV_SPIN_STEP          0.523599f
#define NAV_RCV_MIN_CLEAR          8.0f
#define NAV_RCV_H_WEIGHT           2.0f
#define NAV_RCV_V                  0.2f
#define NAV_RCV_SPIN_RATE          2.0944f /* rad/s */
#define NAV_RCV_STOP_FRONT         35.0f
#define NAV_RCV_TRIGGER_S          0.3f
#define NAV_RCV_MAX_ATTEMPTS       3
#define NAV_RCV_MAX                8

/* ---- làm mượt ---- */
#define NAV_SM_SPACING             40.0f
#define NAV_SM_W_SMOOTH            6.0f
#define NAV_SM_W_SOFT              6.0f
#define NAV_SM_W_HARD              400.0f
#define NAV_SM_W_CURV              300.0f
#define NAV_SM_W_DEV               0.002f

/* ---- profile vận tốc: đoạn thẳng chạy v_max, trước cua giảm tốc theo a_dec, trong cua v <= sqrt(a_lat/k) ---- */
#define NAV_V_MAX                  0.6f
#define NAV_A_LAT                  0.8f
#define NAV_A_ACC                  1.0f
#define NAV_A_DEC                  1.0f
#define NAV_SAMPLE_MM              10.0f

/* ---- đích ---- */
#define NAV_GOAL_Y_MAX             -110.0f /* tâm trục bánh phải xuống dưới mức này */
#define NAV_GOAL_TH_TOL            0.261799f

#endif /* NAV_PARAMS_H */
