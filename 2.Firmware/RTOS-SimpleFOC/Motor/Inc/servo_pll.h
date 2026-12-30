#ifndef SERVO_PLL_H
#define SERVO_PLL_H

/*
 * Servo angle tracking observer (2nd-order PLL / ATO)
 *
 * Input : mechanical absolute angle in radians, range [0, 2*pi)
 * Output: estimated mechanical speed in rad/s
 *
 * Call ServoPLL_Update() once at a fixed sampling frequency.
 * The observer angle is kept in [0, 2*pi).
 */

typedef struct
{
    float dt;       /* sampling period [s] */
    float kp;       /* proportional gain [1/s] */
    float ki_dt;    /* Ki * dt, precomputed */

    float angle;    /* estimated angle [rad], [0, 2*pi) */
    float speed;    /* estimated speed [rad/s] */
    float speed_i;  /* PI integrator state [rad/s] */
} ServoPLL;

#define SERVO_PLL_PI      (3.14159265358979323846f)
#define SERVO_PLL_TWO_PI  (6.28318530717958647692f)

/*
 * sample_hz       : PLL execution frequency [Hz]
 * natural_freq_hz : observer natural frequency [Hz]
 * damping         : damping ratio, commonly around 0.7
 * initial_angle   : first valid encoder angle [rad], [0, 2*pi)
 *
 * Continuous-time design:
 *   Kp = 2*zeta*wn
 *   Ki = wn^2
 *   wn = 2*pi*natural_freq_hz
 */
static inline void ServoPLL_Init(ServoPLL *pll,
                                 float sample_hz,
                                 float natural_freq_hz,
                                 float damping,
                                 float initial_angle)
{
    const float wn = SERVO_PLL_TWO_PI * natural_freq_hz;

    pll->dt      = 1.0f / sample_hz;
    pll->kp      = 2.0f * damping * wn;
    pll->ki_dt   = wn * wn * pll->dt;

    pll->angle   = initial_angle;
    pll->speed   = 0.0f;
    pll->speed_i = 0.0f;
}

/* Re-synchronize the observer to a valid encoder angle. */
static inline void ServoPLL_Reset(ServoPLL *pll, float angle)
{
    pll->angle   = angle;
    pll->speed   = 0.0f;
    pll->speed_i = 0.0f;
}

/*
 * Run one PLL/ATO step.
 * measured_angle must be in [0, 2*pi).
 * Returns estimated mechanical speed [rad/s].
 */
static inline float ServoPLL_Update(ServoPLL *pll, float measured_angle)
{
    float error = measured_angle - pll->angle;

    /* Shortest angular distance. Both angles are already normalized,
       so one correction is sufficient. */
    if (error > SERVO_PLL_PI)
    {
        error -= SERVO_PLL_TWO_PI;
    }
    else if (error < -SERVO_PLL_PI)
    {
        error += SERVO_PLL_TWO_PI;
    }

    /* PI loop filter: integral term is the tracked base speed. */
    pll->speed_i += pll->ki_dt * error;
    pll->speed = pll->speed_i + pll->kp * error;

    /* Integrate tracked speed to obtain tracked angle. */
    pll->angle += pll->speed * pll->dt;

    if (pll->angle >= SERVO_PLL_TWO_PI)
    {
        pll->angle -= SERVO_PLL_TWO_PI;
    }
    else if (pll->angle < 0.0f)
    {
        pll->angle += SERVO_PLL_TWO_PI;
    }

    return pll->speed;
}

#endif /* SERVO_PLL_H */
