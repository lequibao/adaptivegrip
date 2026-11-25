/**
 * @file adaptive_grip.h
 * @brief Adaptive layer (brief section 18): hold-current selection from the compliance class. Kept separate from
 *        the motor-control layer.
 */
#ifndef AG_ADAPTIVE_GRIP_H
#define AG_ADAPTIVE_GRIP_H

#include "ag_types.h"
#include "system/config.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Hold current for an object class, bounded by grip_current_max_a. */
float Adaptive_HoldCurrent(const ag_config_t *cfg, ag_object_class_t object_class);

#ifdef __cplusplus
}
#endif

#endif /* AG_ADAPTIVE_GRIP_H */
