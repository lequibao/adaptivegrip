/**
 * @file friction_map.h
 * @brief What the load angle reads along the travel with nothing in the way, so it can be taken off before
 *        anything is judged.
 *
 * A mechanism with friction does not run at a flat load angle. On the printed screw vise this was written for
 * it rose once per screw turn from 0.15 to about 0.5 rad, and the estimate rippled at twice the electrical
 * frequency on top; both repeat with position [bench 2026-11-24]. On the geared finger the level runs from
 * -0.05 to 0.33 rad along the travel [bench 2026-11-25]. A stop level and a measuring window laid over that
 * see the mechanism as much as the object.
 *
 * The map is learned in one closing move with the jaws empty: the fast loop averages the load-angle estimate
 * per position bin. Afterwards a lookup gives the learned level at any position, and the reflex works on the
 * excess over it.
 *
 * Positions are mechanical radians at the motor, in the frame of the position reference. The map is therefore
 * only good while that reference still means the same place: clear it when the stage is re-enabled, after a
 * homing, and whenever a pole may have slipped.
 */
#ifndef AG_FRICTION_MAP_H
#define AG_FRICTION_MAP_H

#include "ag_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef AG_FRICTION_MAP_BINS
#define AG_FRICTION_MAP_BINS 640u
#endif

typedef struct
{
    int16_t  base_mrad[AG_FRICTION_MAP_BINS];  /**< Learned load angle per bin, mrad; FRICTION_MAP_EMPTY = none. */
    float    origin_rad;      /**< Position of the start of bin 0. */
    float    dir;             /**< +1 / -1: the direction of travel the map was learned in. */
    float    bin_rad;         /**< Width of one bin. */
    volatile bool valid;      /**< Learned and usable (read by the fast loop). */
    volatile bool learning;   /**< A learning move is in progress (the fast loop is writing). */
    int32_t  acc_bin;         /**< Bin being averaged, -1 = none yet. */
    float    acc_sum;
    uint16_t acc_n;
    uint16_t learned;         /**< Bins that hold a value. */
    int32_t  first;           /**< First and last learned bin. */
    int32_t  last;
} friction_map_t;

#define FRICTION_MAP_EMPTY  ((int16_t) -32768)

/** Forget everything. */
void FrictionMap_Clear(friction_map_t *fm);
/** Start learning: positions run from @p origin_rad in direction @p dir, @p travel_rad is what the bins cover. */
void FrictionMap_LearnStart(friction_map_t *fm, float origin_rad, float dir, float travel_rad);
/** Fast loop, while learning: one usable load-angle sample (positive = loaded) at this position. */
void FrictionMap_LearnSample(friction_map_t *fm, float pos_rad, float delta_rad);
/** End of the learning move. Fills gaps between learned bins; the map becomes valid if at least
 *  @p min_bins hold a value. Returns the validity. */
bool FrictionMap_LearnFinish(friction_map_t *fm, uint16_t min_bins);
/** Stop learning and keep nothing. */
void FrictionMap_LearnAbort(friction_map_t *fm);
/** Fast loop: the learned load angle at this position (interpolated between bins). False where the map has
 *  nothing: not valid, or the position is outside what was learned. */
bool FrictionMap_Lookup(const friction_map_t *fm, float pos_rad, float *base_rad);

#ifdef __cplusplus
}
#endif

#endif /* AG_FRICTION_MAP_H */
