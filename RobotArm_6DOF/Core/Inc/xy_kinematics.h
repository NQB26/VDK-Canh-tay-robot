#ifndef XY_KINEMATICS_H
#define XY_KINEMATICS_H

#include <math.h>
#include <stdint.h>

/* Bach planar model. Positions in mm, angles in integer servo degrees.
 * Zero relative angle is 90 degrees for each of J2, J3 and J5. */
#define LINK1_MM 100.0f
#define LINK2_MM 100.0f
#define LINK3_MM  90.0f
#define XY_MIN_DEG 45
#define XY_MAX_DEG 135
#define XY_TOL_MM 1.5f
#define DEG_TO_RAD 0.01745329252f

typedef struct { float x, y; } Point;

static Point ForwardXY(int a, int b, int c)
{
  float q1 = (a - 90) * DEG_TO_RAD;
  float q2 = q1 + (b - 90) * DEG_TO_RAD;
  float q3 = q2 + (c - 90) * DEG_TO_RAD;
  Point tip = {
    LINK1_MM*cosf(q1) + LINK2_MM*cosf(q2) + LINK3_MM*cosf(q3),
    LINK1_MM*sinf(q1) + LINK2_MM*sinf(q2) + LINK3_MM*sinf(q3)
  };
  return tip;
}

/* Search the actual integer PWM setpoints. For each J2/J3 pair rotate
 * the goal into the last link's frame. Its closest allowed J5 is the
 * rounded direction to the goal, clipped to the joint limits. */
static int SolveXY(Point goal, const uint8_t start[3], uint8_t out[3])
{
  /* Allow 1 micrometre for serial and floating-point rounding at full reach. */
  const float reach = LINK1_MM + LINK2_MM + LINK3_MM + 0.001f;
  if (!isfinite(goal.x) || !isfinite(goal.y) ||
      goal.x*goal.x + goal.y*goal.y > reach*reach) return 0;
  for (unsigned i = 0; i < 3; ++i)
    if (start[i] < XY_MIN_DEG || start[i] > XY_MAX_DEG) return 0;

  static Point axis[XY_MAX_DEG - XY_MIN_DEG + 1];
  static uint8_t initialized;
  if (!initialized)
  {
    for (int a = XY_MIN_DEG; a <= XY_MAX_DEG; ++a)
    {
      axis[a-XY_MIN_DEG].x = cosf((a-90)*DEG_TO_RAD);
      axis[a-XY_MIN_DEG].y = sinf((a-90)*DEG_TO_RAD);
    }
    initialized = 1U;
  }

  float best = -1.0f;
  for (int a = XY_MIN_DEG; a <= XY_MAX_DEG; ++a)
  {
    Point u = axis[a-XY_MIN_DEG];
    float x = goal.x*u.x + goal.y*u.y - LINK1_MM;
    float y = goal.y*u.x - goal.x*u.y;
    for (int b = XY_MIN_DEG; b <= XY_MAX_DEG; ++b)
    {
      Point v = axis[b-XY_MIN_DEG];
      float dx = x*v.x + y*v.y - LINK2_MM;
      float dy = y*v.x - x*v.y;
      float r2 = dx*dx + dy*dy;
      if (r2 < (LINK3_MM-XY_TOL_MM)*(LINK3_MM-XY_TOL_MM) ||
          r2 > (LINK3_MM+XY_TOL_MM)*(LINK3_MM+XY_TOL_MM)) continue;
      int c = 90 + (int)lroundf(atan2f(dy,dx)/DEG_TO_RAD);
      if (c < XY_MIN_DEG) c = XY_MIN_DEG;
      if (c > XY_MAX_DEG) c = XY_MAX_DEG;
      Point w = axis[c-XY_MIN_DEG];
      dx -= LINK3_MM*w.x;
      dy -= LINK3_MM*w.y;
      float error2 = dx*dx + dy*dy;
      if (error2 > XY_TOL_MM*XY_TOL_MM) continue;
      /* Prefer nearby configurations over flipping the elbow for a
       * small gain in nominal accuracy. */
      int da = a-start[0], db = b-start[1], dc = c-start[2];
      float cost = error2 + 0.002f*(da*da + db*db + dc*dc);
      if (best < 0.0f || cost < best)
      {
        best = cost;
        out[0] = (uint8_t)a;
        out[1] = (uint8_t)b;
        out[2] = (uint8_t)c;
      }
    }
  }
  return best >= 0.0f;
}

#endif
