#include "planner.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void progress(unsigned iteration, const Cycle *best)
{
    if (best && (iteration % 7 == 0 || iteration == PSO_UPDATES))
        printf("iteration %2u/%u | best cycle %.6f s | predicted peak %.4f mm\n",
               iteration, PSO_UPDATES, best->cycle_s, best->peak_mm);
}

static void print_result(Profile p, Cycle result)
{
    printf("%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%d\n",
           p.rise_s, p.cruise_s, p.fall_s, result.move_s, result.peak_speed_m_s,
           result.peak_acceleration_m_s2, result.peak_mm, result.settle_s,
           result.cycle_s, result.feasible);
}

int main(int argc, char **argv)
{
    if (argc != 2 && argc != 5) {
        fprintf(stderr, "Usage: planner_demo LIMIT_MM [RISE_S CRUISE_S FALL_S]\n");
        return 2;
    }
    char *end;
    const float input = strtof(argv[1], &end);
    if (*end || !(input > 0.0f && input <= 12.32f)) {
        fprintf(stderr, "Enter a liquid-rise limit between 0 and 12.32 mm.\n");
        return 2;
    }
    const float limit = input > CUP_LIMIT_MM ? CUP_LIMIT_MM : input;
    if (argc == 5) {
        float times[3];
        for (unsigned i = 0; i < 3; ++i) {
            times[i] = strtof(argv[i + 2], &end);
            if (*end || !isfinite(times[i]) || times[i] > 10.0f ||
                (i == 1 ? times[i] < 0.0f : times[i] <= 0.0f)) {
                fprintf(stderr, "Invalid duration: %s\n", argv[i + 2]);
                return 2;
            }
        }
        const Profile p = {times[0], times[1], times[2]};
        print_result(p, evaluate_profile(p, limit, 0.001f));
        return 0;
    }
    Profile p;
    Cycle result;
    printf("Low-damping model | %.2f mm limit | %u particles | seed 21\n",
           limit, PSO_PARTICLES);
    if (!optimize_profile(limit, 21, progress, &p, &result)) {
        puts("No feasible profile found.");
        return 1;
    }
    printf("Move %.3f s | peak %.2f mm | %.2f cups/min (simulation)\n",
           result.move_s, result.peak_mm, 60.0f / result.cycle_s);
    puts("rise_s,cruise_s,fall_s,move_s,top_m_s,max_acc_m_s2,peak_mm,settle_s,cycle_s,feasible");
    print_result(p, result);
    return 0;
}
