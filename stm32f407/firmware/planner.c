#include "planner.h"
#include <math.h>

static const float max_speed = 0.70f;
static const float max_accel = 2.00f;
static const float search_step = 0.002f;
static const float result_step = 0.001f;
/* First-mode frequency for the Python factory model: 80 mm ID, 300 mL. */
static const float omega = 21.1625598741f;
static const float damping = 0.030f;

static inline float minf(float a, float b) { return a < b ? a : b; }
static inline float maxf(float a, float b) { return a > b ? a : b; }

static float duration(Profile p)
{
    return p.rise_s + p.cruise_s + p.fall_s;
}

static float top_speed(Profile p)
{
    return STEP_DISTANCE_M / (p.cruise_s + 0.5f * (p.rise_s + p.fall_s));
}

static float ramp_accel(float fraction, float span, float top)
{
    return 6.0f * top * fraction * (1.0f - fraction) / span;
}

static Motion motion_at(Profile p, float move, float top, float time)
{
    if (time <= 0.0f || time >= move)
        return (Motion){0.0f, 0.0f};
    if (time < p.rise_s) {
        const float u = time / p.rise_s;
        return (Motion){top * u * u * (3.0f - 2.0f * u), ramp_accel(u, p.rise_s, top)};
    }
    if (time < p.rise_s + p.cruise_s)
        return (Motion){top, 0.0f};
    const float u = (move - time) / p.fall_s;
    return (Motion){top * u * u * (3.0f - 2.0f * u), -ramp_accel(u, p.fall_s, top)};
}

Motion profile_motion(Profile p, float time_s)
{
    return motion_at(p, duration(p), top_speed(p), time_s);
}

static float slope(float height, float rate, float force)
{
    return force - (2.0f * damping * omega) * rate - (omega * omega) * height;
}

Cycle evaluate_profile(Profile p, float limit_mm, float step_s)
{
    const float move = duration(p);
    const float top = top_speed(p);
    float peak = 0.0f, height = 0.0f, rate = 0.0f;
    const unsigned steps = (unsigned)ceilf(move / step_s);
    const float step = move / (float)steps;
    const float decay = damping * omega;
    const float gain = omega * omega * 0.04f / 9.81f;
    float force_start = 0.0f;
    for (unsigned i = 0; i < steps; ++i) {
        const float midpoint = ((float)i + 0.5f) * step;
        const float end = (float)(i + 1) * step;
        const float force_mid = -gain * motion_at(p, move, top, midpoint).acceleration_m_s2;
        const float force_end = -gain * motion_at(p, move, top, end).acceleration_m_s2;
        const float half = step * 0.5f;
        const float k1 = rate, l1 = slope(height, rate, force_start);
        const float k2 = rate + half * l1;
        const float l2 = slope(height + half * k1, k2, force_mid);
        const float k3 = rate + half * l2;
        const float l3 = slope(height + half * k2, k3, force_mid);
        const float k4 = rate + step * l3;
        const float l4 = slope(height + step * k3, k4, force_end);
        height += (step / 6.0f) * (k1 + 2.0f * k2 + 2.0f * k3 + k4);
        rate += (step / 6.0f) * (l1 + 2.0f * l2 + 2.0f * l3 + l4);
        peak = maxf(peak, fabsf(height));
        force_start = force_end;
    }

    /* Free response after arrival. The envelope bounds every later sample. */
    const float damped = sqrtf(omega * omega - decay * decay);
    const float sine_term = (rate + decay * height) / damped;
    float envelope = sqrtf(height * height + sine_term * sine_term);
    const float wait = envelope > 0.001f ? logf(envelope / 0.001f) / decay : 0.0f;
    const float fade = expf(-decay * step_s);
    const float cosine = fade * cosf(damped * step_s);
    const float sine = fade * sinf(damped * step_s);
    float q = height, component = sine_term;
    for (unsigned i = 1; envelope > peak && (float)i * step_s < wait + 0.6f; ++i) {
        const float next = q * cosine + component * sine;
        component = component * cosine - q * sine;
        q = next;
        envelope *= fade;
        peak = maxf(peak, fabsf(q));
    }
    if (wait > 0.0f) {
        const float at_wait = expf(-decay * wait) *
            (height * cosf(damped * wait) + sine_term * sinf(damped * wait));
        peak = maxf(peak, fabsf(at_wait));
    }

    const float acceleration = 1.5f * top / minf(p.rise_s, p.fall_s);
    const float peak_mm = peak * 1000.0f;
    const float fill_s = 0.12f + 300.0f / 420.0f;
    const float cycle = move + maxf(fill_s, wait + 0.55f);
    return (Cycle){move, top, acceleration, peak_mm, wait, cycle,
                   peak_mm <= limit_mm && top <= max_speed && acceleration <= max_accel};
}

typedef struct { unsigned order; float value; } Score;
typedef struct {
    float position[3], velocity[3], best[3];
    Score score;
} Particle;

static Profile make_profile(const float x[3])
{
    return (Profile){x[0], x[1], x[2]};
}

static Score score(Profile p, float limit)
{
    /* Feasible profiles rank first, then by production cycle time. */
    const float speed = top_speed(p);
    const float accel = 1.5f * speed / minf(p.rise_s, p.fall_s);
    const float excess = maxf(0.0f, speed / max_speed - 1.0f) +
                         maxf(0.0f, accel / max_accel - 1.0f);
    if (excess > 0.0f)
        return (Score){1, excess};
    const Cycle result = evaluate_profile(p, limit, search_step);
    return result.feasible ? (Score){0, result.cycle_s}
                           : (Score){1, maxf(0.0f, result.peak_mm / limit - 1.0f)};
}

static bool better(Score a, Score b)
{
    return a.order < b.order || (a.order == b.order && a.value < b.value);
}

static float uniform(uint32_t *state)
{
    uint32_t x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return (float)(x >> 8) * (1.0f / 16777216.0f);
}

bool optimize_profile(float limit_mm, uint32_t seed, Progress progress,
                      Profile *profile, Cycle *cycle)
{
    if (!(limit_mm > 0.0f && limit_mm <= CUP_LIMIT_MM))
        return false;
    uint32_t random = seed ? seed : 1u;
    const float lower[] = {0.20f, 0.0f, 0.20f};
    const float upper[] = {0.90f, 0.85f, 0.90f};
    Particle swarm[PSO_PARTICLES];
    float global[3];
    Score global_score = {2, 0.0f};
    bool found = false;
    for (unsigned iteration = 0; iteration <= PSO_UPDATES; ++iteration) {
        for (unsigned i = 0; i < PSO_PARTICLES; ++i) {
            Particle *p = &swarm[i];
            for (unsigned axis = 0; axis < 3; ++axis) {
                const float lo = lower[axis], hi = upper[axis];
                if (iteration == 0) {
                    p->position[axis] = lo + (hi - lo) * uniform(&random);
                    p->velocity[axis] = (uniform(&random) * 0.2f - 0.1f) * (hi - lo);
                } else {
                    const float x = p->position[axis];
                    const float personal = 1.49f * uniform(&random) * (p->best[axis] - x);
                    const float social = 1.49f * uniform(&random) * (global[axis] - x);
                    const float velocity = 0.72f * p->velocity[axis] + personal + social;
                    const float next = x + velocity;
                    p->position[axis] = minf(hi, maxf(lo, next));
                    p->velocity[axis] = next < lo || next > hi ? 0.0f : velocity;
                }
            }
            const Score current = score(make_profile(p->position), limit_mm);
            if (iteration == 0 || better(current, p->score)) {
                p->score = current;
                for (unsigned axis = 0; axis < 3; ++axis)
                    p->best[axis] = p->position[axis];
            }
            if (current.order == 0 && (!found || current.value <= cycle->cycle_s + 0.0005f)) {
                const Profile candidate = make_profile(p->position);
                const Cycle checked = evaluate_profile(candidate, limit_mm, result_step);
                if (checked.feasible && (!found || checked.cycle_s < cycle->cycle_s)) {
                    *profile = candidate;
                    *cycle = checked;
                    found = true;
                }
            }
        }
        /* One shared leader for every particle in the next iteration. */
        for (unsigned i = 0; i < PSO_PARTICLES; ++i) {
            if (!better(swarm[i].score, global_score))
                continue;
            global_score = swarm[i].score;
            for (unsigned axis = 0; axis < 3; ++axis)
                global[axis] = swarm[i].best[axis];
        }
        if (progress)
            progress(iteration, found ? cycle : 0);
    }
    return found;
}
