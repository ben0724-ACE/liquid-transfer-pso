#ifndef PLANNER_H
#define PLANNER_H

#include <stdbool.h>
#include <stdint.h>

enum { PSO_PARTICLES = 24, PSO_UPDATES = 42 };
#define CUP_LIMIT_MM 12.316896f
#define STEP_DISTANCE_M 0.160f

typedef struct {
    float rise_s, cruise_s, fall_s;
} Profile;

typedef struct {
    float speed_m_s, acceleration_m_s2;
} Motion;

typedef struct {
    float move_s, peak_speed_m_s, peak_acceleration_m_s2;
    float peak_mm, settle_s, cycle_s;
    bool feasible;
} Cycle;

typedef void (*Progress)(unsigned iteration, const Cycle *best);

Motion profile_motion(Profile profile, float time_s);
Cycle evaluate_profile(Profile profile, float limit_mm, float step_s);
bool optimize_profile(float limit_mm, uint32_t seed, Progress progress,
                      Profile *profile, Cycle *cycle);

#endif
