#ifndef __BSP_CONTROL_LIMITS_H
#define __BSP_CONTROL_LIMITS_H

/*
 * Original-firmware regression ceilings.  These record the hard limits in
 * baseline commit 7f071c4; they are ceilings, not permission to relax the
 * active safeguards below.
 */
#define CONTROL_BASELINE_TARGET_LIMIT_N       (25.0f)
#define CONTROL_BASELINE_TENSION_TRIP_N       (100.0f)
#define CONTROL_BASELINE_OUTPUT_LIMIT         (300.0f)
#define CONTROL_BASELINE_OUTPUT_STEP          (10.0f)

/*
 * Active control envelope.  Keep these no less restrictive than the baseline
 * ceilings above.  All command sources pass through bsp_control.c.
 */
#define CONTROL_TARGET_LIMIT_N       (25.0f)
#define CONTROL_TENSION_TRIP_N       (100.0f)
#define CONTROL_OUTPUT_LIMIT         (300.0f)
#define CONTROL_DIRECT_OUTPUT_LIMIT  (150.0f)
#define CONTROL_OUTPUT_STEP          (10.0f)

#endif
