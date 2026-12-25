/*
 * endpoint_defs.c
 *
 * 由 tools/gen_endpoints.py 从 params.json 生成，请勿手工修改。
 */

#include <math.h>
#include <string.h>
#include "endpoint_defs.h"
#include "endpoint.h"
#include "user_config.h"
#include "hw_config.h"
#include "structs.h"
#include "timing.h"
#include "main.h"
#include "cogging.h"
#include "slcan.h"
#include "scope.h"
#include "stall.h"
#include "overload.h"

const char endpoint_json[] =
"[{\"name\":\"config.i_bw\",\"id\":1,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"Hz\",\"min\":100.0,\"max\":4000.0,\"persist\":true},{\"name\":\"config.dt_comp\",\"id\":266,\"type\":\"float\",\"access\":\"rw\",\"min\":0.0,\"max\":0.012,\"persist\":true},{\"name\":\"config.dt_comp_tol\",\"id\":267,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"A\",\"min\":0.01,\"max\":5.0,\"persist\":true},{\"name\":\"config.i_max\",\"id\":2,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"A\",\"min\":0.0,\"max\":148.0,\"persist\":true},{\"name\":\"config.i_fw_max\",\"id\":3,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"A\",\"min\":0.0,\"max\":33.0,\"persist\":true},{\"name\":\"config.i_max_cont\",\"id\":4,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"A\",\"min\":0.0,\"max\":40.0,\"persist\":true},{\"name\":\"config.i_cal\",\"id\":5,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"A\",\"min\":0.0,\"max\":20.0,\"persist\":true},{\"name\":\"config.theta_min\",\"id\":6,\""
"type\":\"float\",\"access\":\"rw\",\"unit\":\"rad\",\"persist\":true},{\"name\":\"config.theta_max\",\"id\":7,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"rad\",\"persist\":true},{\"name\":\"config.p_max\",\"id\":8,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"rad\",\"min\":0.0,\"persist\":true},{\"name\":\"config.p_min\",\"id\":9,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"rad\",\"max\":0.0,\"persist\":true},{\"name\":\"config.v_max\",\"id\":10,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"rad/s\",\"min\":0.0,\"persist\":true},{\"name\":\"config.v_min\",\"id\":11,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"rad/s\",\"max\":0.0,\"persist\":true},{\"name\":\"config.kp_max\",\"id\":12,\"type\":\"float\",\"access\":\"rw\",\"min\":0.0,\"persist\":true},{\"name\":\"config.kd_max\",\"id\":13,\"type\":\"float\",\"access\":\"rw\",\"min\":0.0,\"persist\":true},{\"name\":\"config.pos_gain\",\"id\":136,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"(rad/s)"
"/rad\",\"min\":0.0,\"max\":1000.0,\"persist\":true},{\"name\":\"config.pos_deadband\",\"id\":325,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"rad\",\"min\":0.0,\"max\":0.01,\"persist\":true},{\"name\":\"config.vel_gain\",\"id\":137,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"A/(rad/s)\",\"min\":0.0,\"max\":2000.0,\"persist\":true},{\"name\":\"config.vel_integrator_gain\",\"id\":138,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"A/(rad/s)/s\",\"min\":0.0,\"max\":200000.0,\"persist\":true},{\"name\":\"config.pos_ff_gain\",\"id\":139,\"type\":\"float\",\"access\":\"rw\",\"min\":0.0,\"max\":2.0,\"persist\":true},{\"name\":\"config.accel_limit\",\"id\":140,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"rad/s^2\",\"min\":0.0,\"max\":100000.0,\"persist\":true},{\"name\":\"config.decel_limit\",\"id\":181,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"rad/s^2\",\"min\":0.0,\"max\":100000.0,\"persist\":true},{\"name\":\"config.vel_ramp_"
"rate\",\"id\":210,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"rad/s^2\",\"min\":0.0,\"max\":100000.0,\"persist\":true},{\"name\":\"config.trap_vel_limit\",\"id\":211,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"rad/s\",\"min\":0.0,\"max\":200.0,\"persist\":true},{\"name\":\"config.trap_accel_limit\",\"id\":212,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"rad/s^2\",\"min\":0.0,\"max\":100000.0,\"persist\":true},{\"name\":\"config.trap_decel_limit\",\"id\":213,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"rad/s^2\",\"min\":0.0,\"max\":100000.0,\"persist\":true},{\"name\":\"config.trap_jerk_limit\",\"id\":324,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"rad/s^3\",\"min\":0.0,\"max\":1000000.0,\"persist\":true},{\"name\":\"config.input_mode\",\"id\":182,\"type\":\"int32\",\"access\":\"rw\",\"min\":0,\"max\":10,\"persist\":true},{\"name\":\"config.input_bw\",\"id\":183,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"1/s\",\"min\":1.0"
",\"max\":200.0,\"persist\":true},{\"name\":\"config.torque_ramp_rate\",\"id\":184,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"N-m/s\",\"min\":0.0,\"max\":10000.0,\"persist\":true},{\"name\":\"config.enable_vel_limit\",\"id\":185,\"type\":\"bool\",\"access\":\"rw\",\"persist\":true},{\"name\":\"config.enable_torque_vel_lim\",\"id\":186,\"type\":\"bool\",\"access\":\"rw\",\"persist\":true},{\"name\":\"config.enable_mtpa\",\"id\":287,\"type\":\"bool\",\"access\":\"rw\",\"persist\":true},{\"name\":\"config.mtpa_id_frac\",\"id\":288,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"\",\"min\":0.0,\"max\":0.95,\"persist\":true},{\"name\":\"config.pos_error_fault\",\"id\":141,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"rad\",\"min\":0.0,\"max\":1000.0,\"persist\":true},{\"name\":\"config.stall_enable\",\"id\":300,\"type\":\"bool\",\"access\":\"rw\",\"persist\":true},{\"name\":\"config.stall_impedance_en\",\"id\":301,\"type\":\"bool\",\"ac"
"cess\":\"rw\",\"persist\":true},{\"name\":\"config.stall_time_ms\",\"id\":302,\"type\":\"int32\",\"access\":\"rw\",\"unit\":\"ms\",\"min\":0,\"max\":60000,\"persist\":true},{\"name\":\"config.stall_v_min\",\"id\":303,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"rad/s\",\"min\":0.0,\"max\":200.0,\"persist\":true},{\"name\":\"config.stall_err_frac\",\"id\":304,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"\",\"min\":0.0,\"max\":1.0,\"persist\":true},{\"name\":\"config.stall_err_min\",\"id\":305,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"rad/s\",\"min\":0.0,\"max\":200.0,\"persist\":true},{\"name\":\"config.stall_i_frac\",\"id\":306,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"\",\"min\":0.0,\"max\":1.0,\"persist\":true},{\"name\":\"config.pll_bandwidth\",\"id\":142,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"rad/s\",\"min\":20.0,\"max\":5000.0,\"persist\":true},{\"name\":\"config.inertia\",\"id\":151,\"type\":\"float\",\"access\":\"r"
"w\",\"unit\":\"kg\\u00b7m^2\",\"min\":0.0,\"max\":100.0,\"persist\":true},{\"name\":\"config.omega_c\",\"id\":159,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"rad/s\",\"min\":50.0,\"max\":1200.0,\"persist\":true},{\"name\":\"config.tune_margin\",\"id\":160,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"x\",\"min\":0.2,\"max\":5.0,\"persist\":true},{\"name\":\"config.vel_loop_prescaler\",\"id\":143,\"type\":\"int32\",\"access\":\"rw\",\"min\":1,\"max\":100,\"persist\":true},{\"name\":\"config.pos_loop_prescaler\",\"id\":144,\"type\":\"int32\",\"access\":\"rw\",\"min\":1,\"max\":100,\"persist\":true},{\"name\":\"config.gr\",\"id\":14,\"type\":\"float\",\"access\":\"rw\",\"min\":0.001,\"persist\":true},{\"name\":\"config.kt\",\"id\":15,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"N-m/A\",\"min\":0.0001,\"persist\":true},{\"name\":\"config.ppairs\",\"id\":16,\"type\":\"float\",\"access\":\"rw\",\"min\":1.0,\"max\":64.0,\"persist\":true},{\"name"
"\":\"config.r_phase\",\"id\":17,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"Ohm\",\"persist\":true},{\"name\":\"config.l_d\",\"id\":133,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"H\",\"min\":1e-06,\"max\":0.01,\"persist\":true},{\"name\":\"config.l_q\",\"id\":134,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"H\",\"min\":1e-06,\"max\":0.01,\"persist\":true},{\"name\":\"config.r_nominal\",\"id\":18,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"Ohm\",\"persist\":true},{\"name\":\"config.r_th\",\"id\":19,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"C/W\",\"persist\":true},{\"name\":\"config.c_th\",\"id\":20,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"J/C\",\"persist\":true},{\"name\":\"config.temp_max\",\"id\":21,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"C\",\"min\":0.0,\"max\":150.0,\"persist\":true},{\"name\":\"config.phase_order\",\"id\":22,\"type\":\"int32\",\"access\":\"rw\",\"min\":0,\"max\":1,\"persist\":true},{\"name\":\"config.ca"
"n_id\",\"id\":23,\"type\":\"int32\",\"access\":\"rw\",\"min\":0,\"max\":127,\"persist\":true},{\"name\":\"config.can_master\",\"id\":24,\"type\":\"int32\",\"access\":\"rw\",\"min\":0,\"max\":127,\"persist\":true},{\"name\":\"config.can_timeout\",\"id\":25,\"type\":\"int32\",\"access\":\"rw\",\"unit\":\"ms\",\"min\":0,\"max\":100000,\"persist\":true},{\"name\":\"config.can_prot\",\"id\":120,\"type\":\"int32\",\"access\":\"rw\",\"min\":0,\"max\":2,\"persist\":true},{\"name\":\"config.can_baud\",\"id\":121,\"type\":\"int32\",\"access\":\"rw\",\"unit\":\"bit/s\",\"min\":50000,\"max\":5000000,\"persist\":true},{\"name\":\"config.can_hb_ms\",\"id\":122,\"type\":\"int32\",\"access\":\"rw\",\"unit\":\"ms\",\"min\":0,\"max\":10000,\"persist\":true},{\"name\":\"config.can_tdc\",\"id\":162,\"type\":\"int32\",\"access\":\"rw\",\"unit\":\"tq\",\"min\":-1,\"max\":31,\"persist\":true},{\"name\":\"config.canopen_pos_units\",\"id\":318,\"type\":\"float\",\"access\":\"r"
"w\",\"min\":1.0,\"max\":16777216.0,\"persist\":true},{\"name\":\"config.canopen_rated_torque\",\"id\":319,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"N\\u00b7m\",\"min\":0.0,\"max\":1000.0,\"persist\":true},{\"name\":\"config.usb_proto\",\"id\":292,\"type\":\"int32\",\"access\":\"rw\",\"min\":0,\"max\":1,\"persist\":true},{\"name\":\"config.m_zero\",\"id\":26,\"type\":\"int32\",\"access\":\"rw\",\"persist\":true},{\"name\":\"config.e_zero\",\"id\":27,\"type\":\"int32\",\"access\":\"rw\",\"persist\":true},{\"name\":\"config.vbus_ov_trip\",\"id\":163,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"V\",\"min\":10.0,\"max\":100.0,\"persist\":true},{\"name\":\"config.vbus_uv_trip\",\"id\":164,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"V\",\"min\":0.0,\"max\":100.0,\"persist\":true},{\"name\":\"config.i_dc_max\",\"id\":165,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"A\",\"min\":0.0,\"max\":100.0,\"persist\":true},{\"name\":\"config.torque"
"_lim\",\"id\":166,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"N-m\",\"min\":0.0,\"max\":100.0,\"persist\":true},{\"name\":\"config.mit_tau_max\",\"id\":243,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"N-m\",\"min\":0.0,\"max\":80.0,\"persist\":true},{\"name\":\"config.fet_temp_en\",\"id\":167,\"type\":\"bool\",\"access\":\"rw\",\"persist\":true},{\"name\":\"config.fet_temp_lo\",\"id\":168,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"C\",\"min\":0.0,\"max\":200.0,\"persist\":true},{\"name\":\"config.fet_temp_hi\",\"id\":169,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"C\",\"min\":0.0,\"max\":200.0,\"persist\":true},{\"name\":\"config.mot_temp_en\",\"id\":170,\"type\":\"bool\",\"access\":\"rw\",\"persist\":true},{\"name\":\"config.mot_temp_lo\",\"id\":171,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"C\",\"min\":0.0,\"max\":200.0,\"persist\":true},{\"name\":\"config.mot_temp_hi\",\"id\":172,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"C"
"\",\"min\":0.0,\"max\":200.0,\"persist\":true},{\"name\":\"config.pre_calibrated\",\"id\":173,\"type\":\"bool\",\"access\":\"rw\",\"persist\":true},{\"name\":\"config.gear_teeth_first\",\"id\":195,\"type\":\"int32\",\"access\":\"rw\",\"min\":1,\"max\":400,\"persist\":true},{\"name\":\"config.gear_teeth_sec\",\"id\":196,\"type\":\"int32\",\"access\":\"rw\",\"min\":1,\"max\":400,\"persist\":true},{\"name\":\"config.gear_sec_reversed\",\"id\":208,\"type\":\"bool\",\"access\":\"rw\",\"persist\":true},{\"name\":\"config.gear_zero_phase\",\"id\":198,\"type\":\"float\",\"access\":\"rw\",\"min\":0.0,\"max\":1.0,\"persist\":true},{\"name\":\"config.gear_zero_count\",\"id\":199,\"type\":\"int32\",\"access\":\"rw\",\"persist\":true},{\"name\":\"config.gear_ref_valid\",\"id\":200,\"type\":\"bool\",\"access\":\"rw\",\"persist\":true},{\"name\":\"config.cogging_en\",\"id\":218,\"type\":\"bool\",\"access\":\"rw\",\"persist\":true},{\"name\":\"config.c"
"ogging_valid\",\"id\":219,\"type\":\"bool\",\"access\":\"rw\",\"persist\":true},{\"name\":\"config.cogging_gain\",\"id\":220,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"x\",\"min\":0.0,\"max\":2.0,\"persist\":true},{\"name\":\"config.cogging_max\",\"id\":221,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"A\",\"min\":0.0,\"max\":10.0,\"persist\":true},{\"name\":\"config.cogging_pos_thr\",\"id\":222,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"rad\",\"min\":1e-05,\"max\":0.01,\"persist\":true},{\"name\":\"config.fric_coulomb\",\"id\":274,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"A\",\"min\":0.0,\"max\":10.0,\"persist\":true},{\"name\":\"config.fric_viscous\",\"id\":275,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"A/(rad/s)\",\"min\":0.0,\"max\":1.0,\"persist\":true},{\"name\":\"config.fric_eps\",\"id\":276,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"rad/s\",\"min\":0.0001,\"max\":1.0,\"persist\":true},{\"name\":\"config.vel_est"
"_noise\",\"id\":277,\"type\":\"float\",\"access\":\"rw\",\"min\":0.0005,\"max\":0.05,\"persist\":true},{\"name\":\"config.vel_ctrl_noise\",\"id\":281,\"type\":\"float\",\"access\":\"rw\",\"min\":0.001,\"max\":0.2,\"persist\":true},{\"name\":\"config.dither_amp\",\"id\":282,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"A\",\"min\":0.0,\"max\":2.0,\"persist\":true},{\"name\":\"config.dither_freq\",\"id\":283,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"Hz\",\"min\":10.0,\"max\":5000.0,\"persist\":true},{\"name\":\"config.dither_v_max\",\"id\":284,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"rad/s\",\"min\":0.0,\"max\":20.0,\"persist\":true},{\"name\":\"config.vel_sched_en\",\"id\":278,\"type\":\"bool\",\"access\":\"rw\",\"persist\":true},{\"name\":\"config.cogging_settle_ms\",\"id\":223,\"type\":\"int32\",\"access\":\"rw\",\"unit\":\"ms\",\"min\":0,\"max\":500,\"persist\":true},{\"name\":\"config.cogging_avg\",\"id\":224,\"type\":\"int32\""
",\"access\":\"rw\",\"unit\":\"cycle\",\"min\":1,\"max\":400,\"persist\":true},{\"name\":\"config.cogging_detrend\",\"id\":237,\"type\":\"int32\",\"access\":\"rw\",\"min\":0,\"max\":6,\"persist\":true},{\"name\":\"config.cogging_method\",\"id\":238,\"type\":\"int32\",\"access\":\"rw\",\"min\":0,\"max\":1,\"persist\":true},{\"name\":\"config.cogging_sweep_ms\",\"id\":239,\"type\":\"int32\",\"access\":\"rw\",\"unit\":\"ms\",\"min\":500,\"max\":20000,\"persist\":true},{\"name\":\"config.cogging_index\",\"id\":225,\"type\":\"int32\",\"access\":\"rw\",\"min\":0,\"max\":1023},{\"name\":\"config.overload_enable\",\"id\":309,\"type\":\"bool\",\"access\":\"rw\",\"persist\":true},{\"name\":\"config.overload_current\",\"id\":310,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"A\",\"min\":0.0,\"max\":40.0,\"persist\":true},{\"name\":\"config.overload_tau\",\"id\":311,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"s\",\"min\":0.0,\"max\":3600.0,\"persist\":tr"
"ue},{\"name\":\"config.overload_cool_tau\",\"id\":312,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"s\",\"min\":0.0,\"max\":3600.0,\"persist\":true},{\"name\":\"config.overload_warn\",\"id\":313,\"type\":\"float\",\"access\":\"rw\",\"min\":0.0,\"max\":1.0,\"persist\":true},{\"name\":\"config.overload_foldback\",\"id\":314,\"type\":\"float\",\"access\":\"rw\",\"min\":0.0,\"max\":1.0,\"persist\":true},{\"name\":\"command.t_ff\",\"id\":128,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"N-m\"},{\"name\":\"command.p_des\",\"id\":129,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"rad\"},{\"name\":\"command.v_des\",\"id\":130,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"rad/s\",\"min\":-200.0,\"max\":200.0},{\"name\":\"command.kp\",\"id\":131,\"type\":\"float\",\"access\":\"rw\"},{\"name\":\"command.kd\",\"id\":132,\"type\":\"float\",\"access\":\"rw\"},{\"name\":\"command.mode\",\"id\":145,\"type\":\"int32\",\"access\":\"rw\",\"min\":0,\"max\":2},{\"name\""
":\"telemetry.v_bus\",\"id\":28,\"type\":\"float\",\"access\":\"r\",\"unit\":\"V\"},{\"name\":\"telemetry.v_bus_raw\",\"id\":29,\"type\":\"float\",\"access\":\"r\",\"unit\":\"V\"},{\"name\":\"telemetry.i_a\",\"id\":30,\"type\":\"float\",\"access\":\"r\",\"unit\":\"A\"},{\"name\":\"telemetry.i_b\",\"id\":31,\"type\":\"float\",\"access\":\"r\",\"unit\":\"A\"},{\"name\":\"telemetry.i_c\",\"id\":32,\"type\":\"float\",\"access\":\"r\",\"unit\":\"A\"},{\"name\":\"telemetry.i_d\",\"id\":33,\"type\":\"float\",\"access\":\"r\",\"unit\":\"A\"},{\"name\":\"telemetry.i_q\",\"id\":34,\"type\":\"float\",\"access\":\"r\",\"unit\":\"A\"},{\"name\":\"telemetry.i_d_filt\",\"id\":35,\"type\":\"float\",\"access\":\"r\",\"unit\":\"A\"},{\"name\":\"telemetry.i_q_filt\",\"id\":36,\"type\":\"float\",\"access\":\"r\",\"unit\":\"A\"},{\"name\":\"telemetry.v_d\",\"id\":37,\"type\":\"float\",\"access\":\"r\",\"unit\":\"V\"},{\"name\":\"telemetry.v_q\",\"id\":38,\"type\":\"float\",\"access\":\"r\",\"unit\":\"V"
"\"},{\"name\":\"telemetry.theta_mech\",\"id\":39,\"type\":\"float\",\"access\":\"r\",\"unit\":\"rad\"},{\"name\":\"telemetry.theta_elec\",\"id\":40,\"type\":\"float\",\"access\":\"r\",\"unit\":\"rad\"},{\"name\":\"telemetry.dtheta_mech\",\"id\":41,\"type\":\"float\",\"access\":\"r\",\"unit\":\"rad/s\"},{\"name\":\"telemetry.dtheta_elec\",\"id\":42,\"type\":\"float\",\"access\":\"r\",\"unit\":\"rad/s\"},{\"name\":\"telemetry.position\",\"id\":43,\"type\":\"float\",\"access\":\"r\",\"unit\":\"rad\"},{\"name\":\"telemetry.position_motor\",\"id\":44,\"type\":\"float\",\"access\":\"r\",\"unit\":\"rad\"},{\"name\":\"telemetry.velocity\",\"id\":45,\"type\":\"float\",\"access\":\"r\",\"unit\":\"rad/s\"},{\"name\":\"telemetry.velocity_motor\",\"id\":46,\"type\":\"float\",\"access\":\"r\",\"unit\":\"rad/s\"},{\"name\":\"telemetry.velocity_diff\",\"id\":279,\"type\":\"float\",\"access\":\"r\",\"unit\":\"rad/s\"},{\"name\":\"telemetry.vel_lag_ms\",\"id\":280,\"type\":\""
"float\",\"access\":\"r\",\"unit\":\"ms\"},{\"name\":\"telemetry.count\",\"id\":47,\"type\":\"int32\",\"access\":\"r\"},{\"name\":\"telemetry.torque\",\"id\":48,\"type\":\"float\",\"access\":\"r\",\"unit\":\"N-m\"},{\"name\":\"telemetry.p_des\",\"id\":49,\"type\":\"float\",\"access\":\"r\",\"unit\":\"rad\"},{\"name\":\"telemetry.v_des\",\"id\":50,\"type\":\"float\",\"access\":\"r\",\"unit\":\"rad/s\"},{\"name\":\"telemetry.kp\",\"id\":51,\"type\":\"float\",\"access\":\"r\"},{\"name\":\"telemetry.kd\",\"id\":52,\"type\":\"float\",\"access\":\"r\"},{\"name\":\"telemetry.t_ff\",\"id\":53,\"type\":\"float\",\"access\":\"r\",\"unit\":\"N-m\"},{\"name\":\"telemetry.i_q_des\",\"id\":54,\"type\":\"float\",\"access\":\"r\",\"unit\":\"A\"},{\"name\":\"telemetry.fw_int\",\"id\":55,\"type\":\"float\",\"access\":\"r\",\"unit\":\"A\"},{\"name\":\"telemetry.fault\",\"id\":56,\"type\":\"uint32\",\"access\":\"r\"},{\"name\":\"telemetry.stall_timer\",\"id\":307,\"type\":\"float\",\"access"
"\":\"r\",\"unit\":\"s\"},{\"name\":\"telemetry.stall_flags\",\"id\":308,\"type\":\"uint8\",\"access\":\"r\"},{\"name\":\"telemetry.gate_drive\",\"id\":57,\"type\":\"bool\",\"access\":\"r\"},{\"name\":\"telemetry.mode\",\"id\":58,\"type\":\"uint8\",\"access\":\"r\"},{\"name\":\"telemetry.loop_count\",\"id\":59,\"type\":\"uint32\",\"access\":\"r\"},{\"name\":\"telemetry.can_timeout_count\",\"id\":60,\"type\":\"int32\",\"access\":\"r\"},{\"name\":\"telemetry.temperature\",\"id\":61,\"type\":\"float\",\"access\":\"r\",\"unit\":\"C\"},{\"name\":\"telemetry.mos_temp\",\"id\":174,\"type\":\"float\",\"access\":\"r\",\"unit\":\"C\"},{\"name\":\"telemetry.mot_temp\",\"id\":175,\"type\":\"float\",\"access\":\"r\",\"unit\":\"C\"},{\"name\":\"telemetry.i_bus\",\"id\":176,\"type\":\"float\",\"access\":\"r\",\"unit\":\"A\"},{\"name\":\"telemetry.i_d_des\",\"id\":177,\"type\":\"float\",\"access\":\"r\",\"unit\":\"A\"},{\"name\":\"telemetry.mechanical_power\",\"id\":178,\"type"
"\":\"float\",\"access\":\"r\",\"unit\":\"W\"},{\"name\":\"telemetry.sensor_mode\",\"id\":179,\"type\":\"uint8\",\"access\":\"r\"},{\"name\":\"telemetry.resistance\",\"id\":62,\"type\":\"float\",\"access\":\"r\",\"unit\":\"Ohm\"},{\"name\":\"telemetry.can_tec\",\"id\":63,\"type\":\"uint8\",\"access\":\"r\"},{\"name\":\"telemetry.can_rec\",\"id\":64,\"type\":\"uint8\",\"access\":\"r\"},{\"name\":\"telemetry.can_lec\",\"id\":65,\"type\":\"uint8\",\"access\":\"r\"},{\"name\":\"telemetry.can_ep_events\",\"id\":320,\"type\":\"uint32\",\"access\":\"r\"},{\"name\":\"telemetry.can_tx_aborted\",\"id\":321,\"type\":\"uint32\",\"access\":\"r\"},{\"name\":\"telemetry.slcan_rx_frames\",\"id\":293,\"type\":\"uint32\",\"access\":\"r\"},{\"name\":\"telemetry.slcan_tx_frames\",\"id\":294,\"type\":\"uint32\",\"access\":\"r\"},{\"name\":\"telemetry.slcan_dropped\",\"id\":295,\"type\":\"uint32\",\"access\":\"r\"},{\"name\":\"telemetry.slcan_baud_reject\",\"id\":296,\"t"
"ype\":\"uint32\",\"access\":\"r\"},{\"name\":\"telemetry.encoder_ppairs\",\"id\":66,\"type\":\"float\",\"access\":\"r\"},{\"name\":\"telemetry.encoder_lost_frames\",\"id\":67,\"type\":\"int32\",\"access\":\"r\"},{\"name\":\"telemetry.sec_enc_raw\",\"id\":201,\"type\":\"int32\",\"access\":\"r\"},{\"name\":\"telemetry.sec_enc_present\",\"id\":209,\"type\":\"bool\",\"access\":\"r\"},{\"name\":\"telemetry.sec_enc_phase\",\"id\":202,\"type\":\"float\",\"access\":\"r\"},{\"name\":\"telemetry.sec_enc_lost_frames\",\"id\":203,\"type\":\"int32\",\"access\":\"r\"},{\"name\":\"telemetry.gear_abs_turns\",\"id\":204,\"type\":\"float\",\"access\":\"r\",\"unit\":\"turn\"},{\"name\":\"telemetry.encoder_raw\",\"id\":79,\"type\":\"int32\",\"access\":\"r\"},{\"name\":\"telemetry.encoder_turns\",\"id\":80,\"type\":\"int32\",\"access\":\"r\"},{\"name\":\"telemetry.encoder_elec_angle\",\"id\":81,\"type\":\"float\",\"access\":\"r\",\"unit\":\"rad\"},{\"name\":\"telem"
"etry.encoder_elec_velocity\",\"id\":82,\"type\":\"float\",\"access\":\"r\",\"unit\":\"rad/s\"},{\"name\":\"telemetry.dtc_u\",\"id\":83,\"type\":\"float\",\"access\":\"r\"},{\"name\":\"telemetry.dtc_v\",\"id\":84,\"type\":\"float\",\"access\":\"r\"},{\"name\":\"telemetry.dtc_w\",\"id\":85,\"type\":\"float\",\"access\":\"r\"},{\"name\":\"telemetry.i_mag_max\",\"id\":86,\"type\":\"float\",\"access\":\"r\",\"unit\":\"A\"},{\"name\":\"telemetry.i_scale\",\"id\":87,\"type\":\"float\",\"access\":\"r\",\"unit\":\"A/count\"},{\"name\":\"telemetry.flux_linkage\",\"id\":88,\"type\":\"float\",\"access\":\"r\",\"unit\":\"Wb\"},{\"name\":\"telemetry.ld_lq_diff\",\"id\":135,\"type\":\"float\",\"access\":\"r\",\"unit\":\"H\"},{\"name\":\"telemetry.current_kt_eff\",\"id\":289,\"type\":\"float\",\"access\":\"r\",\"unit\":\"N-m/A\"},{\"name\":\"telemetry.mtpa_id\",\"id\":290,\"type\":\"float\",\"access\":\"r\",\"unit\":\"A\"},{\"name\":\"telemetry.mtpa_gain\",\"id\":291,\"type"
"\":\"float\",\"access\":\"r\",\"unit\":\"\"},{\"name\":\"telemetry.current_k_d\",\"id\":214,\"type\":\"float\",\"access\":\"r\",\"unit\":\"V/A\"},{\"name\":\"telemetry.current_k_q\",\"id\":215,\"type\":\"float\",\"access\":\"r\",\"unit\":\"V/A\"},{\"name\":\"telemetry.current_ki_d\",\"id\":216,\"type\":\"float\",\"access\":\"r\"},{\"name\":\"telemetry.current_ki_q\",\"id\":217,\"type\":\"float\",\"access\":\"r\"},{\"name\":\"telemetry.v_setpoint\",\"id\":146,\"type\":\"float\",\"access\":\"r\",\"unit\":\"rad/s\"},{\"name\":\"telemetry.vel_integral\",\"id\":147,\"type\":\"float\",\"access\":\"r\",\"unit\":\"A\"},{\"name\":\"telemetry.pos_err\",\"id\":148,\"type\":\"float\",\"access\":\"r\",\"unit\":\"rad\"},{\"name\":\"telemetry.vel_err\",\"id\":149,\"type\":\"float\",\"access\":\"r\",\"unit\":\"rad/s\"},{\"name\":\"telemetry.velocity_pll\",\"id\":150,\"type\":\"float\",\"access\":\"r\",\"unit\":\"rad/s\"},{\"name\":\"telemetry.pos_error_fault_suggest\",\"i"
"d\":152,\"type\":\"float\",\"access\":\"r\",\"unit\":\"rad\"},{\"name\":\"telemetry.adc_a_offset\",\"id\":89,\"type\":\"int32\",\"access\":\"r\"},{\"name\":\"telemetry.adc_b_offset\",\"id\":90,\"type\":\"int32\",\"access\":\"r\"},{\"name\":\"telemetry.adc_c_offset\",\"id\":91,\"type\":\"int32\",\"access\":\"r\"},{\"name\":\"telemetry.adc_a_raw\",\"id\":92,\"type\":\"int32\",\"access\":\"r\"},{\"name\":\"telemetry.adc_b_raw\",\"id\":93,\"type\":\"int32\",\"access\":\"r\"},{\"name\":\"telemetry.adc_c_raw\",\"id\":94,\"type\":\"int32\",\"access\":\"r\"},{\"name\":\"telemetry.observer_qd_in\",\"id\":95,\"type\":\"float\",\"access\":\"r\"},{\"name\":\"telemetry.observer_qd_out\",\"id\":96,\"type\":\"float\",\"access\":\"r\"},{\"name\":\"telemetry.observer_k\",\"id\":97,\"type\":\"float\",\"access\":\"r\"},{\"name\":\"telemetry.observer_trust\",\"id\":98,\"type\":\"float\",\"access\":\"r\"},{\"name\":\"telemetry.observer_delta_t\",\"id\":99,\"type\":\"fl"
"oat\",\"access\":\"r\",\"unit\":\"C\"},{\"name\":\"telemetry.inertia_state\",\"id\":155,\"type\":\"uint8\",\"access\":\"r\"},{\"name\":\"telemetry.inertia_break_current\",\"id\":156,\"type\":\"float\",\"access\":\"r\",\"unit\":\"A\"},{\"name\":\"telemetry.inertia_accel_lo\",\"id\":157,\"type\":\"float\",\"access\":\"r\",\"unit\":\"rad/s^2\"},{\"name\":\"telemetry.inertia_accel_hi\",\"id\":158,\"type\":\"float\",\"access\":\"r\",\"unit\":\"rad/s^2\"},{\"name\":\"telemetry.cogging_ff\",\"id\":226,\"type\":\"float\",\"access\":\"r\",\"unit\":\"A\"},{\"name\":\"telemetry.cogging_value\",\"id\":227,\"type\":\"float\",\"access\":\"r\",\"unit\":\"A\"},{\"name\":\"telemetry.cogging_pass1\",\"id\":240,\"type\":\"float\",\"access\":\"r\",\"unit\":\"A\"},{\"name\":\"telemetry.cogging_pass2\",\"id\":241,\"type\":\"float\",\"access\":\"r\",\"unit\":\"A\"},{\"name\":\"telemetry.scope_state\",\"id\":252,\"type\":\"uint8\",\"access\":\"r\"},{\"name\":\"telemetry.scope"
"_freq\",\"id\":253,\"type\":\"float\",\"access\":\"r\",\"unit\":\"Hz\"},{\"name\":\"telemetry.scope_cmd_amp\",\"id\":254,\"type\":\"float\",\"access\":\"r\",\"unit\":\"A\"},{\"name\":\"telemetry.scope_fb_amp\",\"id\":255,\"type\":\"float\",\"access\":\"r\",\"unit\":\"A\"},{\"name\":\"telemetry.scope_gain_db\",\"id\":256,\"type\":\"float\",\"access\":\"r\",\"unit\":\"dB\"},{\"name\":\"telemetry.scope_phase\",\"id\":257,\"type\":\"float\",\"access\":\"r\",\"unit\":\"deg\"},{\"name\":\"telemetry.scope_clip\",\"id\":265,\"type\":\"uint8\",\"access\":\"r\"},{\"name\":\"telemetry.scope_dc\",\"id\":258,\"type\":\"float\",\"access\":\"r\",\"unit\":\"A\"},{\"name\":\"telemetry.scope_noise\",\"id\":259,\"type\":\"float\",\"access\":\"r\",\"unit\":\"A\"},{\"name\":\"telemetry.scope_motion\",\"id\":260,\"type\":\"float\",\"access\":\"r\",\"unit\":\"deg\"},{\"name\":\"telemetry.scope_peak\",\"id\":261,\"type\":\"float\",\"access\":\"r\",\"unit\":\"A\"},{\"name\":\"telemetry."
"scope_overshoot\",\"id\":262,\"type\":\"float\",\"access\":\"r\",\"unit\":\"%\"},{\"name\":\"telemetry.scope_settle\",\"id\":264,\"type\":\"float\",\"access\":\"r\",\"unit\":\"s\"},{\"name\":\"telemetry.scope_t90\",\"id\":263,\"type\":\"float\",\"access\":\"r\",\"unit\":\"s\"},{\"name\":\"telemetry.overload_state\",\"id\":315,\"type\":\"uint8\",\"access\":\"r\"},{\"name\":\"telemetry.overload_h\",\"id\":316,\"type\":\"float\",\"access\":\"r\",\"unit\":\"\"},{\"name\":\"telemetry.overload_cap\",\"id\":317,\"type\":\"float\",\"access\":\"r\",\"unit\":\"A\"},{\"name\":\"timing.isr_period\",\"id\":100,\"type\":\"uint32\",\"access\":\"r\"},{\"name\":\"timing.total_avg\",\"id\":285,\"type\":\"float\",\"access\":\"r\",\"unit\":\"cycle\"},{\"name\":\"timing.count\",\"id\":101,\"type\":\"uint32\",\"access\":\"r\"},{\"name\":\"timing.overrun\",\"id\":102,\"type\":\"uint32\",\"access\":\"r\"},{\"name\":\"timing.period_last\",\"id\":103,\"type\":\"uint32\",\"access\":\"r\""
"},{\"name\":\"timing.period_min\",\"id\":104,\"type\":\"uint32\",\"access\":\"r\"},{\"name\":\"timing.period_max\",\"id\":105,\"type\":\"uint32\",\"access\":\"r\"},{\"name\":\"timing.total_last\",\"id\":106,\"type\":\"uint32\",\"access\":\"r\"},{\"name\":\"timing.total_min\",\"id\":107,\"type\":\"uint32\",\"access\":\"r\"},{\"name\":\"timing.total_max\",\"id\":108,\"type\":\"uint32\",\"access\":\"r\"},{\"name\":\"timing.seg_adc_max\",\"id\":109,\"type\":\"uint32\",\"access\":\"r\"},{\"name\":\"timing.seg_enc_max\",\"id\":110,\"type\":\"uint32\",\"access\":\"r\"},{\"name\":\"timing.seg_faults_max\",\"id\":111,\"type\":\"uint32\",\"access\":\"r\"},{\"name\":\"timing.seg_fsm_max\",\"id\":112,\"type\":\"uint32\",\"access\":\"r\"},{\"name\":\"timing.seg_can_max\",\"id\":113,\"type\":\"uint32\",\"access\":\"r\"},{\"name\":\"timing.ext_enc_wait_max\",\"id\":114,\"type\":\"uint32\",\"access\":\"r\"},{\"name\":\"timing.ext_adc_wait_max\",\"id\":115,\"type\""
":\"uint32\",\"access\":\"r\"},{\"name\":\"system.fw_version_major\",\"id\":187,\"type\":\"uint8\",\"access\":\"r\"},{\"name\":\"system.fw_version_minor\",\"id\":188,\"type\":\"uint8\",\"access\":\"r\"},{\"name\":\"system.fw_version_revision\",\"id\":189,\"type\":\"uint8\",\"access\":\"r\"},{\"name\":\"system.fw_version_unreleased\",\"id\":194,\"type\":\"uint8\",\"access\":\"r\"},{\"name\":\"system.hw_version_major\",\"id\":190,\"type\":\"uint8\",\"access\":\"r\"},{\"name\":\"system.hw_version_minor\",\"id\":191,\"type\":\"uint8\",\"access\":\"r\"},{\"name\":\"system.hw_version_variant\",\"id\":192,\"type\":\"uint8\",\"access\":\"r\"},{\"name\":\"system.serial_number\",\"id\":193,\"type\":\"uint64\",\"access\":\"r\"},{\"name\":\"system.prefs_sequence\",\"id\":69,\"type\":\"uint32\",\"access\":\"r\"},{\"name\":\"system.config_schema\",\"id\":117,\"type\":\"uint16\",\"access\":\"r\"},{\"name\":\"system.prefs_loaded\",\"id\":70,\"type\":\"bool\","
"\"access\":\"r\"},{\"name\":\"system.inertia_status\",\"id\":153,\"type\":\"uint8\",\"access\":\"r\"},{\"name\":\"system.save_status\",\"id\":119,\"type\":\"uint8\",\"access\":\"r\"},{\"name\":\"system.gear_status\",\"id\":205,\"type\":\"int8\",\"access\":\"r\"},{\"name\":\"system.can_prot_active\",\"id\":123,\"type\":\"int32\",\"access\":\"r\"},{\"name\":\"system.can_fd\",\"id\":124,\"type\":\"bool\",\"access\":\"r\"},{\"name\":\"system.usb_proto\",\"id\":297,\"type\":\"int32\",\"access\":\"r\"},{\"name\":\"system.slcan_state\",\"id\":298,\"type\":\"int32\",\"access\":\"r\"},{\"name\":\"system.slcan_host_id\",\"id\":299,\"type\":\"int32\",\"access\":\"r\"},{\"name\":\"system.can_baud_active\",\"id\":125,\"type\":\"int32\",\"access\":\"r\",\"unit\":\"bit/s\"},{\"name\":\"system.cogging_status\",\"id\":228,\"type\":\"int8\",\"access\":\"r\"},{\"name\":\"system.cogging_progress\",\"id\":229,\"type\":\"int32\",\"access\":\"r\"},{\"name\":\"system.cogging"
"_progress_total\",\"id\":230,\"type\":\"int32\",\"access\":\"r\"},{\"name\":\"system.cogging_amp\",\"id\":231,\"type\":\"float\",\"access\":\"r\",\"unit\":\"A\"},{\"name\":\"system.cogging_mismatch\",\"id\":232,\"type\":\"float\",\"access\":\"r\",\"unit\":\"A\"},{\"name\":\"system.cogging_bad\",\"id\":233,\"type\":\"uint16\",\"access\":\"r\"},{\"name\":\"action.save\",\"id\":71,\"type\":\"function\",\"access\":\"w\",\"inputs\":[],\"outputs\":[]},{\"name\":\"action.zero\",\"id\":72,\"type\":\"function\",\"access\":\"w\",\"inputs\":[],\"outputs\":[]},{\"name\":\"action.gear_capture\",\"id\":206,\"type\":\"function\",\"access\":\"w\",\"inputs\":[],\"outputs\":[]},{\"name\":\"action.gear_read\",\"id\":207,\"type\":\"function\",\"access\":\"w\",\"inputs\":[],\"outputs\":[]},{\"name\":\"action.idle_mode\",\"id\":73,\"type\":\"function\",\"access\":\"w\",\"inputs\":[],\"outputs\":[]},{\"name\":\"action.clear_fault\",\"id\":74,\"type\":\"function\",\"acces"
"s\":\"w\",\"inputs\":[],\"outputs\":[]},{\"name\":\"action.motor_mode\",\"id\":75,\"type\":\"function\",\"access\":\"w\",\"inputs\":[],\"outputs\":[]},{\"name\":\"action.calibrate\",\"id\":76,\"type\":\"function\",\"access\":\"w\",\"inputs\":[],\"outputs\":[]},{\"name\":\"action.reset_config\",\"id\":126,\"type\":\"function\",\"access\":\"w\",\"inputs\":[],\"outputs\":[]},{\"name\":\"action.erase_config\",\"id\":323,\"type\":\"function\",\"access\":\"w\",\"inputs\":[],\"outputs\":[]},{\"name\":\"action.reboot\",\"id\":127,\"type\":\"function\",\"access\":\"w\",\"inputs\":[],\"outputs\":[]},{\"name\":\"action.enter_dfu_mode\",\"id\":180,\"type\":\"function\",\"access\":\"w\",\"inputs\":[],\"outputs\":[]},{\"name\":\"action.enter_bootloader_mode\",\"id\":242,\"type\":\"function\",\"access\":\"w\",\"inputs\":[],\"outputs\":[]},{\"name\":\"action.reset_timing\",\"id\":116,\"type\":\"function\",\"access\":\"w\",\"inputs\":[],\"outputs\":[]},{"
"\"name\":\"action.measure_inertia\",\"id\":154,\"type\":\"function\",\"access\":\"w\",\"inputs\":[],\"outputs\":[]},{\"name\":\"action.tune_gains\",\"id\":161,\"type\":\"function\",\"access\":\"w\",\"inputs\":[],\"outputs\":[]},{\"name\":\"action.cogging_calibrate\",\"id\":234,\"type\":\"function\",\"access\":\"w\",\"inputs\":[],\"outputs\":[]},{\"name\":\"action.cogging_reset\",\"id\":235,\"type\":\"function\",\"access\":\"w\",\"inputs\":[],\"outputs\":[]},{\"name\":\"action.scope_start\",\"id\":249,\"type\":\"function\",\"access\":\"w\",\"inputs\":[],\"outputs\":[]},{\"name\":\"action.scope_stop\",\"id\":250,\"type\":\"function\",\"access\":\"w\",\"inputs\":[],\"outputs\":[]},{\"name\":\"action.scope_dump\",\"id\":251,\"type\":\"function\",\"access\":\"w\",\"inputs\":[],\"outputs\":[]},{\"name\":\"scope.wave\",\"id\":244,\"type\":\"uint8\",\"access\":\"rw\",\"min\":0,\"max\":3},{\"name\":\"scope.axis\",\"id\":245,\"type\":\"uint8\",\"acces"
"s\":\"rw\",\"min\":0,\"max\":1},{\"name\":\"scope.amp\",\"id\":246,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"A\",\"min\":0.0,\"max\":5.0},{\"name\":\"scope.bias\",\"id\":247,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"A\",\"min\":-5.0,\"max\":5.0},{\"name\":\"scope.freq\",\"id\":248,\"type\":\"float\",\"access\":\"rw\",\"unit\":\"Hz\",\"min\":1.0,\"max\":5000.0},{\"name\":\"scope.decim\",\"id\":286,\"type\":\"int32\",\"access\":\"rw\",\"min\":1,\"max\":400}]";
const uint16_t endpoint_json_len = sizeof(endpoint_json) - 1;
const uint16_t endpoint_json_crc = 0x7D8A;

ep_status_t endpoint_handler(uint16_t id, ep_op_t op, ep_cbuf_t *in, ep_buf_t *out){
	switch(id){
		case EP_CONFIG_I_BW: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 100.0, 4000.0);
				I_BW = v; current_loop_retune(&controller);
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(I_BW))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_DT_COMP: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 0.012);
				DT_COMP = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(DT_COMP))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_DT_COMP_TOL: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.01, 5.0);
				DT_COMP_TOL = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(DT_COMP_TOL))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_I_MAX: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, I_MAX_LIMIT);
				I_MAX = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(I_MAX))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_I_FW_MAX: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 33.0);
				I_FW_MAX = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(I_FW_MAX))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_I_MAX_CONT: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 40.0);
				I_MAX_CONT = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(I_MAX_CONT))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_I_CAL: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 20.0);
				I_CAL = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(I_CAL))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_THETA_MIN: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				THETA_MIN = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(THETA_MIN))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_THETA_MAX: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				THETA_MAX = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(THETA_MAX))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_P_MAX: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				if(v < 0.0){v = 0.0;}
				P_MAX = v; P_MIN = -v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(P_MAX))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_P_MIN: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				if(v > 0.0){v = 0.0;}
				P_MIN = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(P_MIN))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_V_MAX: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				if(v < 0.0){v = 0.0;}
				V_MAX = v; V_MIN = -v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(V_MAX))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_V_MIN: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				if(v > 0.0){v = 0.0;}
				V_MIN = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(V_MIN))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_KP_MAX: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				if(v < 0.0){v = 0.0;}
				KP_MAX = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(KP_MAX))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_KD_MAX: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				if(v < 0.0){v = 0.0;}
				KD_MAX = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(KD_MAX))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_POS_GAIN: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 1000.0);
				POS_GAIN = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(POS_GAIN))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_POS_DEADBAND: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 0.01);
				POS_DEADBAND = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(POS_DEADBAND))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_VEL_GAIN: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 2000.0);
				VEL_GAIN = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(VEL_GAIN))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_VEL_INTEGRATOR_GAIN: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 200000.0);
				VEL_INTEGRATOR_GAIN = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(VEL_INTEGRATOR_GAIN))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_POS_FF_GAIN: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 2.0);
				POS_FF_GAIN = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(POS_FF_GAIN))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_ACCEL_LIMIT: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 100000.0);
				ACCEL_LIMIT = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(ACCEL_LIMIT))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_DECEL_LIMIT: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 100000.0);
				DECEL_LIMIT = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(DECEL_LIMIT))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_VEL_RAMP_RATE: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 100000.0);
				VEL_RAMP_RATE = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(VEL_RAMP_RATE))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_TRAP_VEL_LIMIT: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 200.0);
				TRAP_VEL_LIMIT = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(TRAP_VEL_LIMIT))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_TRAP_ACCEL_LIMIT: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 100000.0);
				TRAP_ACCEL_LIMIT = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(TRAP_ACCEL_LIMIT))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_TRAP_DECEL_LIMIT: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 100000.0);
				TRAP_DECEL_LIMIT = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(TRAP_DECEL_LIMIT))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_TRAP_JERK_LIMIT: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 1000000.0);
				TRAP_JERK_LIMIT = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(TRAP_JERK_LIMIT))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_INPUT_MODE: {
			if(op == EP_OP_WRITE){
				int32_t v;
				if(!ep_get_i32(in, &v)){return EP_ERR_BAD_LEN;}
				v = (int32_t)ep_clampi(v, 0, 10);
				INPUT_MODE = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_i32(out, (int32_t)(INPUT_MODE))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_INPUT_BW: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 1.0, 200.0);
				INPUT_BW = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(INPUT_BW))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_TORQUE_RAMP_RATE: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 10000.0);
				TORQUE_RAMP_RATE = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(TORQUE_RAMP_RATE))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_ENABLE_VEL_LIMIT: {
			if(op == EP_OP_WRITE){
				uint8_t v;
				if(!ep_get_u8(in, &v)){return EP_ERR_BAD_LEN;}
				if(v > 1){v = 1;}
				VEL_LIMIT_EN = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_u8(out, (uint8_t)(VEL_LIMIT_EN))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_ENABLE_TORQUE_VEL_LIM: {
			if(op == EP_OP_WRITE){
				uint8_t v;
				if(!ep_get_u8(in, &v)){return EP_ERR_BAD_LEN;}
				if(v > 1){v = 1;}
				TORQUE_VEL_LIM_EN = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_u8(out, (uint8_t)(TORQUE_VEL_LIM_EN))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_ENABLE_MTPA: {
			if(op == EP_OP_WRITE){
				uint8_t v;
				if(!ep_get_u8(in, &v)){return EP_ERR_BAD_LEN;}
				if(v > 1){v = 1;}
				MTPA_EN = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_u8(out, (uint8_t)(MTPA_EN))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_MTPA_ID_FRAC: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 0.95);
				MTPA_ID_FRAC = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(MTPA_ID_FRAC))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_POS_ERROR_FAULT: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 1000.0);
				POS_ERROR_FAULT = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(POS_ERROR_FAULT))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_STALL_ENABLE: {
			if(op == EP_OP_WRITE){
				uint8_t v;
				if(!ep_get_u8(in, &v)){return EP_ERR_BAD_LEN;}
				if(v > 1){v = 1;}
				STALL_EN = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_u8(out, (uint8_t)(STALL_EN))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_STALL_IMPEDANCE_EN: {
			if(op == EP_OP_WRITE){
				uint8_t v;
				if(!ep_get_u8(in, &v)){return EP_ERR_BAD_LEN;}
				if(v > 1){v = 1;}
				STALL_IMP_EN = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_u8(out, (uint8_t)(STALL_IMP_EN))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_STALL_TIME_MS: {
			if(op == EP_OP_WRITE){
				int32_t v;
				if(!ep_get_i32(in, &v)){return EP_ERR_BAD_LEN;}
				v = (int32_t)ep_clampi(v, 0, 60000);
				STALL_TIME_MS = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_i32(out, (int32_t)(STALL_TIME_MS))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_STALL_V_MIN: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 200.0);
				STALL_V_MIN = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(STALL_V_MIN))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_STALL_ERR_FRAC: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 1.0);
				STALL_ERR_FRAC = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(STALL_ERR_FRAC))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_STALL_ERR_MIN: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 200.0);
				STALL_ERR_MIN = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(STALL_ERR_MIN))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_STALL_I_FRAC: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 1.0);
				STALL_I_FRAC = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(STALL_I_FRAC))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_PLL_BANDWIDTH: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 20.0, 5000.0);
				PLL_BW = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(PLL_BW))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_INERTIA: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 100.0);
				INERTIA = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(INERTIA))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_OMEGA_C: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 50.0, 1200.0);
				OMEGA_C = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(OMEGA_C))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_TUNE_MARGIN: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.2, 5.0);
				TUNE_MARGIN = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(TUNE_MARGIN))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_VEL_LOOP_PRESCALER: {
			if(op == EP_OP_WRITE){
				int32_t v;
				if(!ep_get_i32(in, &v)){return EP_ERR_BAD_LEN;}
				v = (int32_t)ep_clampi(v, 1, 100);
				VEL_LOOP_PRESCALER = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_i32(out, (int32_t)(VEL_LOOP_PRESCALER))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_POS_LOOP_PRESCALER: {
			if(op == EP_OP_WRITE){
				int32_t v;
				if(!ep_get_i32(in, &v)){return EP_ERR_BAD_LEN;}
				v = (int32_t)ep_clampi(v, 1, 100);
				POS_LOOP_PRESCALER = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_i32(out, (int32_t)(POS_LOOP_PRESCALER))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_GR: {
			if(op == EP_OP_WRITE){
				if(controller.gate_drive_enabled){return EP_ERR_STATE;}
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				if(v < 0.001){v = 0.001;}
				GR = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(GR))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_KT: {
			if(op == EP_OP_WRITE){
				if(controller.gate_drive_enabled){return EP_ERR_STATE;}
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				if(v < 0.0001){v = 0.0001;}
				KT = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(KT))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_PPAIRS: {
			if(op == EP_OP_WRITE){
				if(controller.gate_drive_enabled){return EP_ERR_STATE;}
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 1.0, 64.0);
				PPAIRS = v; comm_encoder.ppairs = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(PPAIRS))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_R_PHASE: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				R_PHASE = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(R_PHASE))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_L_D: {
			if(op == EP_OP_WRITE){
				if(controller.gate_drive_enabled){return EP_ERR_STATE;}
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 1e-06, 0.01);
				L_D = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(L_D))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_L_Q: {
			if(op == EP_OP_WRITE){
				if(controller.gate_drive_enabled){return EP_ERR_STATE;}
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 1e-06, 0.01);
				L_Q = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(L_Q))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_R_NOMINAL: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				R_NOMINAL = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(R_NOMINAL))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_R_TH: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				R_TH = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(R_TH))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_C_TH: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				C_TH = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(C_TH))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_TEMP_MAX: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 150.0);
				TEMP_MAX = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(TEMP_MAX))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_PHASE_ORDER: {
			if(op == EP_OP_WRITE){
				if(controller.gate_drive_enabled){return EP_ERR_STATE;}
				int32_t v;
				if(!ep_get_i32(in, &v)){return EP_ERR_BAD_LEN;}
				v = (int32_t)ep_clampi(v, 0, 1);
				PHASE_ORDER = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_i32(out, (int32_t)(PHASE_ORDER))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_CAN_ID: {
			if(op == EP_OP_WRITE){
				int32_t v;
				if(!ep_get_i32(in, &v)){return EP_ERR_BAD_LEN;}
				v = (int32_t)ep_clampi(v, 0, 127);
				CAN_ID = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_i32(out, (int32_t)(CAN_ID))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_CAN_MASTER: {
			if(op == EP_OP_WRITE){
				int32_t v;
				if(!ep_get_i32(in, &v)){return EP_ERR_BAD_LEN;}
				v = (int32_t)ep_clampi(v, 0, 127);
				CAN_MASTER = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_i32(out, (int32_t)(CAN_MASTER))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_CAN_TIMEOUT: {
			if(op == EP_OP_WRITE){
				int32_t v;
				if(!ep_get_i32(in, &v)){return EP_ERR_BAD_LEN;}
				v = (int32_t)ep_clampi(v, 0, 100000);
				CAN_TIMEOUT = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_i32(out, (int32_t)(CAN_TIMEOUT))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_CAN_PROT: {
			if(op == EP_OP_WRITE){
				int32_t v;
				if(!ep_get_i32(in, &v)){return EP_ERR_BAD_LEN;}
				v = (int32_t)ep_clampi(v, 0, 2);
				CAN_PROT = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_i32(out, (int32_t)(CAN_PROT))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_CAN_BAUD: {
			if(op == EP_OP_WRITE){
				int32_t v;
				if(!ep_get_i32(in, &v)){return EP_ERR_BAD_LEN;}
				v = (int32_t)ep_clampi(v, 50000, 5000000);
				CAN_BAUD = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_i32(out, (int32_t)(CAN_BAUD))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_CAN_HB_MS: {
			if(op == EP_OP_WRITE){
				int32_t v;
				if(!ep_get_i32(in, &v)){return EP_ERR_BAD_LEN;}
				v = (int32_t)ep_clampi(v, 0, 10000);
				CAN_HB_MS = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_i32(out, (int32_t)(CAN_HB_MS))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_CAN_TDC: {
			if(op == EP_OP_WRITE){
				int32_t v;
				if(!ep_get_i32(in, &v)){return EP_ERR_BAD_LEN;}
				v = (int32_t)ep_clampi(v, -1, 31);
				CAN_TDC = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_i32(out, (int32_t)(CAN_TDC))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_CANOPEN_POS_UNITS: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 1.0, 16777216.0);
				CANOPEN_POS_UNITS = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(CANOPEN_POS_UNITS))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_CANOPEN_RATED_TORQUE: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 1000.0);
				CANOPEN_RATED_TORQUE = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(CANOPEN_RATED_TORQUE))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_USB_PROTO: {
			if(op == EP_OP_WRITE){
				int32_t v;
				if(!ep_get_i32(in, &v)){return EP_ERR_BAD_LEN;}
				v = (int32_t)ep_clampi(v, 0, 1);
				USB_PROTO = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_i32(out, (int32_t)(USB_PROTO))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_M_ZERO: {
			if(op == EP_OP_WRITE){
				if(controller.gate_drive_enabled){return EP_ERR_STATE;}
				int32_t v;
				if(!ep_get_i32(in, &v)){return EP_ERR_BAD_LEN;}
				ps_set_m_zero((int32_t)v);
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_i32(out, (int32_t)(M_ZERO))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_E_ZERO: {
			if(op == EP_OP_WRITE){
				if(controller.gate_drive_enabled){return EP_ERR_STATE;}
				int32_t v;
				if(!ep_get_i32(in, &v)){return EP_ERR_BAD_LEN;}
				E_ZERO = v; comm_encoder.e_zero = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_i32(out, (int32_t)(E_ZERO))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_VBUS_OV_TRIP: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 10.0, 100.0);
				VBUS_OV_TRIP = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(VBUS_OV_TRIP))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_VBUS_UV_TRIP: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 100.0);
				VBUS_UV_TRIP = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(VBUS_UV_TRIP))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_I_DC_MAX: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 100.0);
				I_DC_MAX = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(I_DC_MAX))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_TORQUE_LIM: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 100.0);
				TORQUE_LIM = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(TORQUE_LIM))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_MIT_TAU_MAX: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 80.0);
				MIT_TAU_MAX = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(MIT_TAU_MAX))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_FET_TEMP_EN: {
			if(op == EP_OP_WRITE){
				uint8_t v;
				if(!ep_get_u8(in, &v)){return EP_ERR_BAD_LEN;}
				if(v > 1){v = 1;}
				FET_TEMP_EN = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_u8(out, (uint8_t)(FET_TEMP_EN))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_FET_TEMP_LO: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 200.0);
				FET_TEMP_LO = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(FET_TEMP_LO))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_FET_TEMP_HI: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 200.0);
				FET_TEMP_HI = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(FET_TEMP_HI))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_MOT_TEMP_EN: {
			if(op == EP_OP_WRITE){
				uint8_t v;
				if(!ep_get_u8(in, &v)){return EP_ERR_BAD_LEN;}
				if(v > 1){v = 1;}
				MOT_TEMP_EN = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_u8(out, (uint8_t)(MOT_TEMP_EN))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_MOT_TEMP_LO: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 200.0);
				MOT_TEMP_LO = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(MOT_TEMP_LO))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_MOT_TEMP_HI: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 200.0);
				MOT_TEMP_HI = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(MOT_TEMP_HI))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_PRE_CALIBRATED: {
			if(op == EP_OP_WRITE){
				if(controller.gate_drive_enabled){return EP_ERR_STATE;}
				uint8_t v;
				if(!ep_get_u8(in, &v)){return EP_ERR_BAD_LEN;}
				if(v > 1){v = 1;}
				PRE_CALIBRATED = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_u8(out, (uint8_t)(PRE_CALIBRATED))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_GEAR_TEETH_FIRST: {
			if(op == EP_OP_WRITE){
				if(controller.gate_drive_enabled){return EP_ERR_STATE;}
				int32_t v;
				if(!ep_get_i32(in, &v)){return EP_ERR_BAD_LEN;}
				v = (int32_t)ep_clampi(v, 1, 400);
				GEAR_TEETH_FIRST = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_i32(out, (int32_t)(GEAR_TEETH_FIRST))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_GEAR_TEETH_SEC: {
			if(op == EP_OP_WRITE){
				if(controller.gate_drive_enabled){return EP_ERR_STATE;}
				int32_t v;
				if(!ep_get_i32(in, &v)){return EP_ERR_BAD_LEN;}
				v = (int32_t)ep_clampi(v, 1, 400);
				GEAR_TEETH_SEC = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_i32(out, (int32_t)(GEAR_TEETH_SEC))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_GEAR_SEC_REVERSED: {
			if(op == EP_OP_WRITE){
				if(controller.gate_drive_enabled){return EP_ERR_STATE;}
				uint8_t v;
				if(!ep_get_u8(in, &v)){return EP_ERR_BAD_LEN;}
				if(v > 1){v = 1;}
				GEAR_SEC_REVERSED = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_u8(out, (uint8_t)(GEAR_SEC_REVERSED))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_GEAR_ZERO_PHASE: {
			if(op == EP_OP_WRITE){
				if(controller.gate_drive_enabled){return EP_ERR_STATE;}
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 1.0);
				GEAR_ZERO_PHASE = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(GEAR_ZERO_PHASE))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_GEAR_ZERO_COUNT: {
			if(op == EP_OP_WRITE){
				if(controller.gate_drive_enabled){return EP_ERR_STATE;}
				int32_t v;
				if(!ep_get_i32(in, &v)){return EP_ERR_BAD_LEN;}
				GEAR_ZERO_COUNT = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_i32(out, (int32_t)(GEAR_ZERO_COUNT))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_GEAR_REF_VALID: {
			if(op == EP_OP_WRITE){
				if(controller.gate_drive_enabled){return EP_ERR_STATE;}
				uint8_t v;
				if(!ep_get_u8(in, &v)){return EP_ERR_BAD_LEN;}
				if(v > 1){v = 1;}
				GEAR_REF_VALID = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_u8(out, (uint8_t)(GEAR_REF_VALID))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_COGGING_EN: {
			if(op == EP_OP_WRITE){
				uint8_t v;
				if(!ep_get_u8(in, &v)){return EP_ERR_BAD_LEN;}
				if(v > 1){v = 1;}
				COGGING_EN = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_u8(out, (uint8_t)(COGGING_EN))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_COGGING_VALID: {
			if(op == EP_OP_WRITE){
				uint8_t v;
				if(!ep_get_u8(in, &v)){return EP_ERR_BAD_LEN;}
				if(v > 1){v = 1;}
				COGGING_VALID = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_u8(out, (uint8_t)(COGGING_VALID))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_COGGING_GAIN: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 2.0);
				COG_GAIN = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(COG_GAIN))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_COGGING_MAX: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 10.0);
				COG_MAX = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(COG_MAX))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_COGGING_POS_THR: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 1e-05, 0.01);
				COG_POS_THR = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(COG_POS_THR))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_FRIC_COULOMB: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 10.0);
				FRIC_COULOMB = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(FRIC_COULOMB))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_FRIC_VISCOUS: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 1.0);
				FRIC_VISCOUS = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(FRIC_VISCOUS))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_FRIC_EPS: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0001, 1.0);
				FRIC_EPS = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(FRIC_EPS))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_VEL_EST_NOISE: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0005, 0.05);
				VEL_EST_NOISE = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(VEL_EST_NOISE))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_VEL_CTRL_NOISE: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.001, 0.2);
				VEL_CTRL_NOISE = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(VEL_CTRL_NOISE))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_DITHER_AMP: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 2.0);
				DITHER_AMP = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(DITHER_AMP))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_DITHER_FREQ: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 10.0, 5000.0);
				DITHER_FREQ = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(DITHER_FREQ))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_DITHER_V_MAX: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 20.0);
				DITHER_V_MAX = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(DITHER_V_MAX))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_VEL_SCHED_EN: {
			if(op == EP_OP_WRITE){
				uint8_t v;
				if(!ep_get_u8(in, &v)){return EP_ERR_BAD_LEN;}
				if(v > 1){v = 1;}
				VEL_SCHED_EN = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_u8(out, (uint8_t)(VEL_SCHED_EN))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_COGGING_SETTLE_MS: {
			if(op == EP_OP_WRITE){
				int32_t v;
				if(!ep_get_i32(in, &v)){return EP_ERR_BAD_LEN;}
				v = (int32_t)ep_clampi(v, 0, 500);
				COG_SETTLE_MS = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_i32(out, (int32_t)(COG_SETTLE_MS))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_COGGING_AVG: {
			if(op == EP_OP_WRITE){
				int32_t v;
				if(!ep_get_i32(in, &v)){return EP_ERR_BAD_LEN;}
				v = (int32_t)ep_clampi(v, 1, 400);
				COG_AVG = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_i32(out, (int32_t)(COG_AVG))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_COGGING_DETREND: {
			if(op == EP_OP_WRITE){
				int32_t v;
				if(!ep_get_i32(in, &v)){return EP_ERR_BAD_LEN;}
				v = (int32_t)ep_clampi(v, 0, 6);
				COG_DETREND = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_i32(out, (int32_t)(COG_DETREND))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_COGGING_METHOD: {
			if(op == EP_OP_WRITE){
				int32_t v;
				if(!ep_get_i32(in, &v)){return EP_ERR_BAD_LEN;}
				v = (int32_t)ep_clampi(v, 0, 1);
				COG_METHOD = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_i32(out, (int32_t)(COG_METHOD))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_COGGING_SWEEP_MS: {
			if(op == EP_OP_WRITE){
				int32_t v;
				if(!ep_get_i32(in, &v)){return EP_ERR_BAD_LEN;}
				v = (int32_t)ep_clampi(v, 500, 20000);
				COG_SWEEP_MS = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_i32(out, (int32_t)(COG_SWEEP_MS))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_COGGING_INDEX: {
			if(op == EP_OP_WRITE){
				int32_t v;
				if(!ep_get_i32(in, &v)){return EP_ERR_BAD_LEN;}
				v = (int32_t)ep_clampi(v, 0, 1023);
				COG_INDEX = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_i32(out, (int32_t)(COG_INDEX))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_OVERLOAD_ENABLE: {
			if(op == EP_OP_WRITE){
				uint8_t v;
				if(!ep_get_u8(in, &v)){return EP_ERR_BAD_LEN;}
				if(v > 1){v = 1;}
				OVERLOAD_EN = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_u8(out, (uint8_t)(OVERLOAD_EN))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_OVERLOAD_CURRENT: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 40.0);
				OVERLOAD_CURRENT = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(OVERLOAD_CURRENT))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_OVERLOAD_TAU: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 3600.0);
				OVERLOAD_TAU = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(OVERLOAD_TAU))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_OVERLOAD_COOL_TAU: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 3600.0);
				OVERLOAD_COOL_TAU = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(OVERLOAD_COOL_TAU))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_OVERLOAD_WARN: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 1.0);
				OVERLOAD_WARN = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(OVERLOAD_WARN))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_CONFIG_OVERLOAD_FOLDBACK: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 1.0);
				OVERLOAD_FOLDBACK = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(OVERLOAD_FOLDBACK))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_COMMAND_T_FF: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, -TORQUE_FS, TORQUE_FS);
				controller.t_ff = v; controller.timeout = 0;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(controller.t_ff))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_COMMAND_P_DES: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, pos_cmd_lo(), pos_cmd_hi());
				controller.p_des = v; controller.timeout = 0;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(controller.p_des))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_COMMAND_V_DES: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, -200.0, 200.0);
				controller.v_des = v; controller.timeout = 0;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(controller.v_des))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_COMMAND_KP: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, KP_MAX);
				controller.kp = v; controller.timeout = 0;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(controller.kp))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_COMMAND_KD: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, KD_MAX);
				controller.kd = v; controller.timeout = 0;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(controller.kd))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_COMMAND_MODE: {
			if(op == EP_OP_WRITE){
				int32_t v;
				if(!ep_get_i32(in, &v)){return EP_ERR_BAD_LEN;}
				v = (int32_t)ep_clampi(v, 0, 2);
				controller.i_cmd_max = I_MAX; controller.v_limit = V_MAX; controller.timeout = 0; controller.ctrl_mode = (uint8_t)v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_i32(out, (int32_t)(controller.ctrl_mode))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_V_BUS: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.v_bus_filt))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_V_BUS_RAW: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.v_bus))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_I_A: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.i_a))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_I_B: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.i_b))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_I_C: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.i_c))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_I_D: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.i_d))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_I_Q: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.i_q))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_I_D_FILT: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.i_d_filt))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_I_Q_FILT: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.i_q_filt))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_V_D: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.v_d))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_V_Q: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.v_q))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_THETA_MECH: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.theta_mech))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_THETA_ELEC: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.theta_elec))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_DTHETA_MECH: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.dtheta_mech))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_DTHETA_ELEC: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.dtheta_elec))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_POSITION: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(comm_encoder.angle_multiturn / GR))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_POSITION_MOTOR: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(comm_encoder.angle_multiturn))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_VELOCITY: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(comm_encoder.velocity / GR))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_VELOCITY_MOTOR: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(comm_encoder.velocity))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_VELOCITY_DIFF: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(comm_encoder.velocity_diff / GR))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_VEL_LAG_MS: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(comm_encoder.vel_lag * 1000.0f))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_COUNT: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_i32(out, (int32_t)(comm_encoder.count))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_TORQUE: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.i_q_filt * controller.kt_eff * GR))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_P_DES: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.p_des))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_V_DES: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.v_des))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_KP: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.kp))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_KD: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.kd))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_T_FF: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.t_ff))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_I_Q_DES: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.i_q_des))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_FW_INT: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.fw_int))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_FAULT: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u32(out, (uint32_t)(controller.fault))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_STALL_TIMER: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(stall_timer_s()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_STALL_FLAGS: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u8(out, (uint8_t)(stall_flags()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_GATE_DRIVE: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u8(out, (uint8_t)(controller.gate_drive_enabled))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_MODE: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u8(out, (uint8_t)(state.state))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_LOOP_COUNT: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u32(out, (uint32_t)(controller.loop_count))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_CAN_TIMEOUT_COUNT: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_i32(out, (int32_t)(controller.timeout))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_TEMPERATURE: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.mos_temp))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_MOS_TEMP: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.mos_temp))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_MOT_TEMP: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.mot_temp))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_I_BUS: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.i_bus_filt))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_I_D_DES: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.i_d_des))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_MECHANICAL_POWER: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.mech_power))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_SENSOR_MODE: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u8(out, (uint8_t)(0))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_RESISTANCE: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(observer.resistance))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_CAN_TEC: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u8(out, (uint8_t)(can_diag_tec))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_CAN_REC: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u8(out, (uint8_t)(can_diag_rec))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_CAN_LEC: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u8(out, (uint8_t)(can_diag_lec))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_CAN_EP_EVENTS: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u32(out, (uint32_t)(can_diag_ep_events))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_CAN_TX_ABORTED: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u32(out, (uint32_t)(can_diag_tx_aborted))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_SLCAN_RX_FRAMES: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u32(out, (uint32_t)(slcan_rx_frames()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_SLCAN_TX_FRAMES: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u32(out, (uint32_t)(slcan_tx_frames()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_SLCAN_DROPPED: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u32(out, (uint32_t)(slcan_dropped()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_SLCAN_BAUD_REJECT: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u32(out, (uint32_t)(slcan_baud_reject()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_ENCODER_PPAIRS: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(comm_encoder.ppairs))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_ENCODER_LOST_FRAMES: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_i32(out, (int32_t)(comm_encoder.lost_frames))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_SEC_ENC_RAW: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_i32(out, (int32_t)(sec_encoder.raw))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_SEC_ENC_PRESENT: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u8(out, (uint8_t)(sec_encoder.present))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_SEC_ENC_PHASE: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(sec_encoder.phase))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_SEC_ENC_LOST_FRAMES: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_i32(out, (int32_t)(sec_encoder.lost_frames))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_GEAR_ABS_TURNS: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(sec_encoder.abs_turns))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_ENCODER_RAW: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_i32(out, (int32_t)(comm_encoder.raw))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_ENCODER_TURNS: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_i32(out, (int32_t)(comm_encoder.turns))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_ENCODER_ELEC_ANGLE: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(comm_encoder.elec_angle))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_ENCODER_ELEC_VELOCITY: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(comm_encoder.elec_velocity))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_DTC_U: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.dtc_u))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_DTC_V: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.dtc_v))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_DTC_W: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.dtc_w))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_I_MAG_MAX: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.i_mag_max))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_I_SCALE: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.i_scale))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_FLUX_LINKAGE: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.flux_linkage))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_LD_LQ_DIFF: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)((L_D - L_Q)))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_CURRENT_KT_EFF: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.kt_eff))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_MTPA_ID: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.mtpa_id))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_MTPA_GAIN: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(mtpa_gain()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_CURRENT_K_D: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.k_d))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_CURRENT_K_Q: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.k_q))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_CURRENT_KI_D: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.ki_d))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_CURRENT_KI_Q: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.ki_q))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_V_SETPOINT: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.v_setpoint))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_VEL_INTEGRAL: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.vel_integ))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_POS_ERR: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.pos_err))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_VEL_ERR: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.vel_err))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_VELOCITY_PLL: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(comm_encoder.pll_velocity / GR))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_POS_ERROR_FAULT_SUGGEST: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.pos_fault_suggest))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_ADC_A_OFFSET: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_i32(out, (int32_t)(controller.adc_a_offset))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_ADC_B_OFFSET: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_i32(out, (int32_t)(controller.adc_b_offset))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_ADC_C_OFFSET: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_i32(out, (int32_t)(controller.adc_c_offset))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_ADC_A_RAW: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_i32(out, (int32_t)(controller.adc_a_raw))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_ADC_B_RAW: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_i32(out, (int32_t)(controller.adc_b_raw))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_ADC_C_RAW: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_i32(out, (int32_t)(controller.adc_c_raw))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_OBSERVER_QD_IN: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(observer.qd_in))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_OBSERVER_QD_OUT: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(observer.qd_out))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_OBSERVER_K: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(observer.k))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_OBSERVER_TRUST: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(observer.trust))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_OBSERVER_DELTA_T: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(observer.delta_t))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_INERTIA_STATE: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u8(out, (uint8_t)(controller.inertia_state))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_INERTIA_BREAK_CURRENT: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.inertia_i_break))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_INERTIA_ACCEL_LO: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.inertia_acc_lo))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_INERTIA_ACCEL_HI: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.inertia_acc_hi))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_COGGING_FF: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(controller.cog_ff))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_COGGING_VALUE: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(cogging_index_value(COG_INDEX)))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_COGGING_PASS1: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(cogging_pass1_value(COG_INDEX)))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_COGGING_PASS2: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(cogging_pass2_value(COG_INDEX)))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_SCOPE_STATE: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u8(out, (uint8_t)(scope_state()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_SCOPE_FREQ: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(scope_freq_actual()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_SCOPE_CMD_AMP: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(scope_cmd_amplitude()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_SCOPE_FB_AMP: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(scope_fb_amplitude()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_SCOPE_GAIN_DB: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(scope_gain_db()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_SCOPE_PHASE: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(scope_phase()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_SCOPE_CLIP: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u8(out, (uint8_t)(scope_clip()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_SCOPE_DC: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(scope_dc()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_SCOPE_NOISE: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(scope_noise()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_SCOPE_MOTION: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(scope_motion()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_SCOPE_PEAK: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(scope_peak()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_SCOPE_OVERSHOOT: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(scope_overshoot()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_SCOPE_SETTLE: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(scope_settle()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_SCOPE_T90: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(scope_t90()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_OVERLOAD_STATE: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u8(out, (uint8_t)(overload_state()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_OVERLOAD_H: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(overload_h()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TELEMETRY_OVERLOAD_CAP: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(overload_cap()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TIMING_ISR_PERIOD: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u32(out, (uint32_t)(isr_timing.isr_period))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TIMING_TOTAL_AVG: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)((float)isr_timing.total_sum / (float)(isr_timing.n ? isr_timing.n : 1u)))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TIMING_COUNT: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u32(out, (uint32_t)(isr_timing.n))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TIMING_OVERRUN: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u32(out, (uint32_t)(isr_timing.overrun))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TIMING_PERIOD_LAST: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u32(out, (uint32_t)(isr_timing.period_last))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TIMING_PERIOD_MIN: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u32(out, (uint32_t)(isr_timing.period_min))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TIMING_PERIOD_MAX: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u32(out, (uint32_t)(isr_timing.period_max))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TIMING_TOTAL_LAST: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u32(out, (uint32_t)(isr_timing.total_last))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TIMING_TOTAL_MIN: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u32(out, (uint32_t)(isr_timing.total_min))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TIMING_TOTAL_MAX: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u32(out, (uint32_t)(isr_timing.total_max))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TIMING_SEG_ADC_MAX: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u32(out, (uint32_t)(isr_timing.seg_max[ISR_SEG_ADC]))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TIMING_SEG_ENC_MAX: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u32(out, (uint32_t)(isr_timing.seg_max[ISR_SEG_ENC]))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TIMING_SEG_FAULTS_MAX: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u32(out, (uint32_t)(isr_timing.seg_max[ISR_SEG_FAULTS]))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TIMING_SEG_FSM_MAX: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u32(out, (uint32_t)(isr_timing.seg_max[ISR_SEG_FSM]))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TIMING_SEG_CAN_MAX: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u32(out, (uint32_t)(isr_timing.seg_max[ISR_SEG_CAN]))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TIMING_EXT_ENC_WAIT_MAX: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u32(out, (uint32_t)(isr_timing.ext_max[ISR_EXT_ENC_WAIT]))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_TIMING_EXT_ADC_WAIT_MAX: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u32(out, (uint32_t)(isr_timing.ext_max[ISR_EXT_ADC_WAIT]))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_SYSTEM_FW_VERSION_MAJOR: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u8(out, (uint8_t)(FW_VERSION_MAJOR))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_SYSTEM_FW_VERSION_MINOR: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u8(out, (uint8_t)(FW_VERSION_MINOR))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_SYSTEM_FW_VERSION_REVISION: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u8(out, (uint8_t)(FW_VERSION_REVISION))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_SYSTEM_FW_VERSION_UNRELEASED: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u8(out, (uint8_t)(FW_VERSION_UNRELEASED))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_SYSTEM_HW_VERSION_MAJOR: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u8(out, (uint8_t)(HW_VERSION_MAJOR))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_SYSTEM_HW_VERSION_MINOR: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u8(out, (uint8_t)(HW_VERSION_MINOR))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_SYSTEM_HW_VERSION_VARIANT: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u8(out, (uint8_t)(HW_VERSION_VARIANT))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_SYSTEM_SERIAL_NUMBER: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u64(out, (uint64_t)(board_serial_number()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_SYSTEM_PREFS_SEQUENCE: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u32(out, (uint32_t)(prefs.sequence))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_SYSTEM_CONFIG_SCHEMA: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u16(out, (uint16_t)(prefs.schema))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_SYSTEM_PREFS_LOADED: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u8(out, (uint8_t)(prefs.loaded))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_SYSTEM_INERTIA_STATUS: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u8(out, (uint8_t)(controller.inertia_status))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_SYSTEM_SAVE_STATUS: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u8(out, (uint8_t)(state.save_status))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_SYSTEM_GEAR_STATUS: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_i8(out, (int8_t)(state.gear_status))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_SYSTEM_CAN_PROT_ACTIVE: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_i32(out, (int32_t)(can_active_prot()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_SYSTEM_CAN_FD: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u8(out, (uint8_t)(can_is_fd()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_SYSTEM_USB_PROTO: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_i32(out, (int32_t)(usb_proto_active()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_SYSTEM_SLCAN_STATE: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_i32(out, (int32_t)(slcan_state()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_SYSTEM_SLCAN_HOST_ID: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_i32(out, (int32_t)(slcan_host_id()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_SYSTEM_CAN_BAUD_ACTIVE: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_i32(out, (int32_t)(can_active_baud()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_SYSTEM_COGGING_STATUS: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_i8(out, (int8_t)(cogging_status()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_SYSTEM_COGGING_PROGRESS: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_i32(out, (int32_t)(cogging_progress()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_SYSTEM_COGGING_PROGRESS_TOTAL: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_i32(out, (int32_t)(cogging_progress_total()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_SYSTEM_COGGING_AMP: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(cogging_amplitude()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_SYSTEM_COGGING_MISMATCH: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_f32(out, (float)(cogging_mismatch()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_SYSTEM_COGGING_BAD: {
			if(op != EP_OP_READ){return EP_ERR_READ_ONLY;}
			if(!ep_put_u16(out, (uint16_t)(cogging_bad_points()))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_ACTION_SAVE: {
			if(controller.gate_drive_enabled){return EP_ERR_STATE;}
			state.save_status = 0; state.save_pending = 1;
			return EP_OK;
		}
		case EP_ACTION_ZERO: {
			if(!(state.state == MENU_MODE)){return EP_ERR_STATE;}
			state.zero_pending = 1;
			return EP_OK;
		}
		case EP_ACTION_GEAR_CAPTURE: {
			if(controller.gate_drive_enabled){return EP_ERR_STATE;}
			state.gear_status = 0; state.gear_capture_pending = 1;
			return EP_OK;
		}
		case EP_ACTION_GEAR_READ: {
			if(controller.gate_drive_enabled){return EP_ERR_STATE;}
			state.gear_status = 0; state.gear_read_pending = 1;
			return EP_OK;
		}
		case EP_ACTION_IDLE_MODE: {
			request_fsm_state(&state, MENU_MODE);
			return EP_OK;
		}
		case EP_ACTION_CLEAR_FAULT: {
			request_fsm_state(&state, MENU_MODE);
			return EP_OK;
		}
		case EP_ACTION_MOTOR_MODE: {
			if(!(state.state == MENU_MODE && PRE_CALIBRATED)){return EP_ERR_STATE;}
			request_fsm_state(&state, MOTOR_MODE);
			return EP_OK;
		}
		case EP_ACTION_CALIBRATE: {
			if(!(state.state == MENU_MODE)){return EP_ERR_STATE;}
			request_fsm_state(&state, CALIBRATION_MODE);
			return EP_OK;
		}
		case EP_ACTION_RESET_CONFIG: {
			if(controller.gate_drive_enabled){return EP_ERR_STATE;}
			state.save_status = 0; state.reset_config_pending = 1;
			return EP_OK;
		}
		case EP_ACTION_ERASE_CONFIG: {
			if(controller.gate_drive_enabled){return EP_ERR_STATE;}
			state.save_status = 0; state.erase_config_pending = 1;
			return EP_OK;
		}
		case EP_ACTION_REBOOT: {
			state.reboot_pending = 1;
			return EP_OK;
		}
		case EP_ACTION_ENTER_DFU_MODE: {
			if(controller.gate_drive_enabled){return EP_ERR_STATE;}
			state.dfu_pending = 1;
			return EP_OK;
		}
		case EP_ACTION_ENTER_BOOTLOADER_MODE: {
			if(controller.gate_drive_enabled){return EP_ERR_STATE;}
			state.bootloader_pending = 1;
			return EP_OK;
		}
		case EP_ACTION_RESET_TIMING: {
			isr_timing.reset_req = 1;
			return EP_OK;
		}
		case EP_ACTION_MEASURE_INERTIA: {
			if(!(state.state == MENU_MODE && KT > 0.0f && GR > 0.0f && PRE_CALIBRATED)){return EP_ERR_STATE;}
			state.inertia_pending = 1;
			return EP_OK;
		}
		case EP_ACTION_TUNE_GAINS: {
			if(!(state.state == MENU_MODE && INERTIA > 0.0f && KT > 0.0f && GR > 0.0f && PRE_CALIBRATED)){return EP_ERR_STATE;}
			motion_tune_gains(&controller);
			return EP_OK;
		}
		case EP_ACTION_COGGING_CALIBRATE: {
			if(!(state.state == MENU_MODE && PRE_CALIBRATED && GR > 0.0f && POS_GAIN > 0.0f && VEL_GAIN > 0.0f && VEL_INTEGRATOR_GAIN > 0.0f)){return EP_ERR_STATE;}
			state.cogging_pending = 1;
			return EP_OK;
		}
		case EP_ACTION_COGGING_RESET: {
			if(controller.gate_drive_enabled){return EP_ERR_STATE;}
			cogging_reset(&controller);
			return EP_OK;
		}
		case EP_ACTION_SCOPE_START: {
			if(!(controller.gate_drive_enabled)){return EP_ERR_STATE;}
			scope_start(&controller);
			return EP_OK;
		}
		case EP_ACTION_SCOPE_STOP: {
			scope_stop();
			return EP_OK;
		}
		case EP_ACTION_SCOPE_DUMP: {
			scope_request_dump();
			return EP_OK;
		}
		case EP_SCOPE_WAVE: {
			if(op == EP_OP_WRITE){
				uint8_t v;
				if(!ep_get_u8(in, &v)){return EP_ERR_BAD_LEN;}
				v = (uint8_t)ep_clampu((uint32_t)v, 0, 3);
				scope.wave = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_u8(out, (uint8_t)(scope.wave))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_SCOPE_AXIS: {
			if(op == EP_OP_WRITE){
				uint8_t v;
				if(!ep_get_u8(in, &v)){return EP_ERR_BAD_LEN;}
				v = (uint8_t)ep_clampu((uint32_t)v, 0, 1);
				scope.axis = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_u8(out, (uint8_t)(scope.axis))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_SCOPE_AMP: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 0.0, 5.0);
				scope.amp = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(scope.amp))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_SCOPE_BIAS: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, -5.0, 5.0);
				scope.bias = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(scope.bias))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_SCOPE_FREQ: {
			if(op == EP_OP_WRITE){
				float v;
				if(!ep_get_f32(in, &v)){return EP_ERR_BAD_LEN;}
				if(!isfinite(v)){return EP_ERR_BAD_VALUE;}
				v = ep_clampf(v, 1.0, 5000.0);
				scope.freq = v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_f32(out, (float)(scope.freq))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		case EP_SCOPE_DECIM: {
			if(op == EP_OP_WRITE){
				int32_t v;
				if(!ep_get_i32(in, &v)){return EP_ERR_BAD_LEN;}
				v = (int32_t)ep_clampi(v, 1, 400);
				scope.decim = (uint16_t)v;
			}
			if(in->begin != in->end){return EP_ERR_BAD_LEN;}
			if(!ep_put_i32(out, (int32_t)((int32_t)scope.decim))){return EP_ERR_BAD_LEN;}
			return EP_OK;
		}
		default:
			return EP_ERR_UNKNOWN_ID;
	}
}
