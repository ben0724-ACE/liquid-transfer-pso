"""Particle swarm search and equipment-limit checks for cup transfer."""

from dataclasses import dataclass
from random import Random

from baseline import MAX_ACCEL_M_S2, MAX_SPEED_M_S


SEEDS = (7, 21, 42)
# Defaults for this reusable search; factory_line.py passes its own settings.
PARTICLE_COUNT = 32
ITERATIONS = 60
INERTIA = 0.72
PERSONAL_WEIGHT = SWARM_WEIGHT = 1.49


@dataclass
class Particle:
    position: tuple
    velocity: tuple
    best_position: tuple
    best_score: tuple


def motion_violation(profile):
    return (
        max(0, profile.peak_speed / MAX_SPEED_M_S - 1)
        + max(0, profile.peak_acceleration / MAX_ACCEL_M_S2 - 1)
    )


def particle_swarm(
    bounds, starting_point, objective, seed, *,
    particle_count=PARTICLE_COUNT, iterations=ITERATIONS,
):
    """Minimize the caller's score, which can be a tuple of priorities."""
    rng = Random(seed)
    particles = []
    for index in range(particle_count):
        position = (
            starting_point if index == 0 and starting_point is not None
            else tuple(rng.uniform(low, high) for low, high in bounds)
        )
        velocity = tuple(rng.uniform(-0.1, 0.1) * (high - low) for low, high in bounds)
        particles.append(Particle(position, velocity, position, objective(position)))

    leader = min(particles, key=lambda particle: particle.best_score)
    global_best = leader.best_position
    global_score = leader.best_score
    for _ in range(iterations):
        for particle in particles:
            position = []
            velocity = []
            for axis, (low, high) in enumerate(bounds):
                current = particle.position[axis]
                personal_pull = PERSONAL_WEIGHT * rng.random() * (
                    particle.best_position[axis] - current
                )
                swarm_pull = SWARM_WEIGHT * rng.random() * (global_best[axis] - current)
                change = INERTIA * particle.velocity[axis] + personal_pull + swarm_pull
                proposal = current + change
                position.append(min(high, max(low, proposal)))
                # Clear the outward step if the proposal crosses a bound.
                velocity.append(change if low <= proposal <= high else 0.0)

            particle.position = tuple(position)
            particle.velocity = tuple(velocity)
            result = objective(particle.position)
            if result < particle.best_score:
                particle.best_position = particle.position
                particle.best_score = result

        # Update the leader once after all particles have moved.
        leader = min(particles, key=lambda particle: particle.best_score)
        global_best = leader.best_position
        global_score = leader.best_score

    return global_best, global_score
