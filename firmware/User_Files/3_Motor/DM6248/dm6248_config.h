#ifndef DM6248_CONFIG_H
#define DM6248_CONFIG_H
#define DM_TORQUE_LIMIT_NM 1.0f
#define DM_TORQUE_SLEW_NM_S 1.0f
#define DM_POSITION_AMPLITUDE_RAD 0.034906585f
#define DM_SPEED_LIMIT_RAD_S 0.1f
#define DM_RUN_DURATION_MS 5000U
#define DM_TRACK_AMPLITUDE_RAD 0.174532925f
#define DM_TRACK_POSITION_LIMIT_RAD 0.436332313f
#define DM_TRACK_SPEED_LIMIT_RAD_S 0.55f
#define DM_TRACK_TORQUE_LIMIT_NM 2.0f
#define DM_TRACK_DURATION_MS 15000U
#define DM_TRACK_TORQUE_SLEW_NM_S 5.0f
#define DM_PID_KP 15.0f
#define DM_PID_KI 0.5f
#define DM_PID_KD 8.0f
#define DM_SMC_LAMBDA 4.0f
#define DM_SMC_K1 12.0f
#define DM_SMC_K2 15.0f
#define DM_SMC_PHI 0.05f
#define DM_OUTPUT_INERTIA 0.170761f
/* Runtime-configurable bench ceilings. The host may lower them per run but
 * command() clamps every request to these absolute limits. */
#define DM_ABS_MAX_TORQUE_NM 30.0f
#define DM_ABS_MAX_POSITION_RAD 6.283185307f
#define DM_ABS_MAX_SPEED_RAD_S 3.0f
#define DM_ABS_MAX_SLEW_NM_S 500.0f
#define DM_ABS_MAX_DURATION_MS 120000U

/* Validated large-angle demonstration commissioning point. */
#define DM_DEMO_TORQUE_LIMIT_NM 30.0f
#define DM_DEMO_SPEED_LIMIT_RAD_S 3.0f
#define DM_DEMO_POSITION_LIMIT_RAD 6.783185307f
#define DM_DEMO_SMC_INERTIA 0.28f
#define DM_DEMO_SMC_LAMBDA 6.0f
#define DM_DEMO_SMC_K1 10.0f
#define DM_DEMO_SMC_K2 15.0f
#define DM_DEMO_SMC_PHI 0.45f
#define DM_DEMO_SPEED_FILTER_S 0.005f
#endif
